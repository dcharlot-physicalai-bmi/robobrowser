// feetech-bringup.js — the REAL-hardware bring-up layer for a Feetech STS bus (LeRobot SO-100/SO-101,
// Waveshare ST3215). The base hwbridge.js Feetech codec only SYNC-WRITEs goal positions — enough to
// stream, but not enough to safely bring a real arm to life. A physical servo won't move until its
// TORQUE is enabled, and streaming raw full-range [0..1] to a real arm would drive it straight into
// its hard stops. This module adds the missing safety layer:
//
//   • single-servo Protocol-0 frames: PING · READ · WRITE  (checksum-verified against the spec)
//   • torque enable/disable, gentle acceleration + speed limits, goal position
//   • bus SCAN (ping IDs) + health READ (present position / voltage / temperature)
//   • a CALIBRATION model (per-joint home tick + safe min/max + direction) so a sim joint maps to a
//     SAFE servo tick that can never command past the joint's limits
//   • a scripted bring-up SEQUENCE (scan → health → torque-off → capture home → gentle torque-on →
//     move home) and a one-call E-STOP (torque-off all)
//
// Everything here is PURE protocol + browser logic. The packet builders are unit-tested against the
// documented Feetech STS control table with golden byte vectors (tools/feetech-selftest.mjs) — but a
// physical servo actually moving CANNOT be verified without the arm in hand. Treat as bench-ready,
// not hardware-certified, until run against a real SO-101.

// ── Feetech STS/SCS control table (STS3215) ─────────────────────────────────────────────────────
export const REG = {
  ID: 5, BAUD: 6,
  MIN_ANGLE: 9, MAX_ANGLE: 11,           // 2 bytes each — the servo's own EEPROM safe bounds
  TORQUE_ENABLE: 40,                     // 1 byte  0=free (hand-movable) 1=holding/driving
  ACCELERATION: 41,                      // 1 byte  smaller = gentler ramp
  GOAL_POSITION: 42,                     // 2 bytes 0..4095 over ~360°
  GOAL_SPEED: 46,                        // 2 bytes steps/s cap (0 = max)
  PRESENT_POSITION: 56,                  // 2 bytes 0..4095
  PRESENT_SPEED: 58, PRESENT_LOAD: 60,
  PRESENT_VOLTAGE: 62,                   // 1 byte  ~0.1 V units
  PRESENT_TEMP: 63,                      // 1 byte  °C
  MOVING: 66,
};

export const INST = { PING: 0x01, READ: 0x02, WRITE: 0x03, SYNC_WRITE: 0x83 };
export const TICK_MAX = 4095;           // 12-bit position resolution
export const BROADCAST_ID = 0xFE;

// Feetech Protocol-0 checksum: (~(ID + LEN + INST + Σparams)) & 0xFF. (Same family the base
// hwbridge SYNC-WRITE frame already uses; kept here so bring-up frames are self-contained.)
export function checksum(idLenInstParams) {
  let sum = 0; for (const b of idLenInstParams) sum += b;
  return (~sum) & 0xFF;
}

// Build a single-servo instruction frame: FF FF ID LEN INST PARAM… CHK, LEN = nparams + 2.
export function frame(id, inst, params = []) {
  const len = params.length + 2;
  const core = [id & 0xFF, len, inst & 0xFF, ...params.map((p) => p & 0xFF)];
  return Uint8Array.from([0xFF, 0xFF, ...core, checksum(core)]);
}

export const pingFrame = (id) => frame(id, INST.PING, []);
export const readFrame = (id, addr, count) => frame(id, INST.READ, [addr, count]);
const le16 = (v) => [v & 0xFF, (v >> 8) & 0xFF];
export const writeByte = (id, addr, value) => frame(id, INST.WRITE, [addr, value & 0xFF]);
export const writeWord = (id, addr, value) => frame(id, INST.WRITE, [addr, ...le16(value & 0xFFFF)]);

// Convenience writers for the registers a bring-up touches.
export const torqueFrame = (id, on) => writeByte(id, REG.TORQUE_ENABLE, on ? 1 : 0);
export const accelFrame = (id, acc) => writeByte(id, REG.ACCELERATION, clampByte(acc));
export const speedFrame = (id, sp) => writeWord(id, REG.GOAL_SPEED, clampTick(sp, TICK_MAX * 2));
export const goalFrame = (id, tick) => writeWord(id, REG.GOAL_POSITION, clampTick(tick, TICK_MAX));

const clampByte = (v) => Math.max(0, Math.min(255, Math.round(v)));
const clampTick = (v, hi) => Math.max(0, Math.min(hi, Math.round(v)));

// Parse a returned STATUS packet: FF FF ID LEN ERR PARAM… CHK. Returns
// { ok, id, err, params:[…] } or { ok:false, reason } if the frame is malformed / checksum-bad.
export function parseStatus(bytes) {
  const b = Array.from(bytes);
  // find the 0xFF 0xFF header (a bus can carry a leading echo/garbage byte)
  let i = 0; while (i < b.length - 1 && !(b[i] === 0xFF && b[i + 1] === 0xFF)) i++;
  if (i > b.length - 5) return { ok: false, reason: 'no header' };
  const id = b[i + 2], len = b[i + 3];
  const end = i + 4 + (len - 1);                 // ERR + params, then checksum at `end`
  if (end >= b.length) return { ok: false, reason: 'short' };
  const err = b[i + 4];
  const params = b.slice(i + 5, i + 4 + (len - 1));
  const core = b.slice(i + 2, end);              // ID..last-param
  if (((~core.reduce((s, x) => s + x, 0)) & 0xFF) !== b[end]) return { ok: false, reason: 'checksum' };
  return { ok: true, id, err, params };
}

// ── CALIBRATION ─────────────────────────────────────────────────────────────────────────────────
// One entry per joint. `home` is the tick captured at the arm's rest pose; `min`/`max` are the SAFE
// tick bounds (from the servo's own EEPROM angle limits, or a supervised sweep). `invert` flips the
// sim→servo direction. A sim actuator command normalized to [0..1] can NEVER leave [min,max].
export function makeCalibration(ids, opts = {}) {
  const span = opts.safeSpan != null ? opts.safeSpan : 900;   // default ±ticks around home if no limits read
  const home = opts.home || TICK_MAX >> 1;
  return ids.map((id) => ({
    id,
    home: (opts.homes && opts.homes[id] != null) ? opts.homes[id] : home,
    min: (opts.mins && opts.mins[id] != null) ? opts.mins[id] : Math.max(0, home - span),
    max: (opts.maxs && opts.maxs[id] != null) ? opts.maxs[id] : Math.min(TICK_MAX, home + span),
    invert: !!(opts.inverts && opts.inverts[id]),
  }));
}

// Map one normalized [0..1] command through a calibration entry to a SAFE, clamped tick.
export function normToTick(n, cal) {
  const lo = Math.min(cal.min, cal.max), hi = Math.max(cal.min, cal.max);
  const nn = cal.invert ? 1 - clamp01(n) : clamp01(n);
  return Math.max(lo, Math.min(hi, Math.round(lo + nn * (hi - lo))));
}
const clamp01 = (v) => Math.max(0, Math.min(1, v));

// Map a whole normalized vector → SYNC-WRITE goal-position frame for the calibrated bus. This is the
// SAFE replacement for the raw feetech-scs codec: every tick is clamped inside its joint's limits.
export function syncGoalFrame(normVec, calibration) {
  const N = Math.min(normVec.length, calibration.length);
  const ADDR = REG.GOAL_POSITION, L = 2;
  const body = [ADDR, L];
  for (let i = 0; i < N; i++) {
    const t = normToTick(normVec[i], calibration[i]);
    body.push(calibration[i].id & 0xFF, t & 0xFF, (t >> 8) & 0xFF);
  }
  const len = (L + 1) * N + 4;
  const core = [BROADCAST_ID, len, INST.SYNC_WRITE, ...body];
  return Uint8Array.from([0xFF, 0xFF, ...core, checksum(core)]);
}

// ── BRING-UP SEQUENCE ───────────────────────────────────────────────────────────────────────────
// Drives a real bus through a safe power-on. `io` must provide:
//   io.query(bytes, {timeout}) → Promise<Uint8Array|null>   (write a frame, read the status reply)
//   io.send(bytes)             → Promise<void>               (write-only, no reply expected)
//   io.status(msg)             → void                        (optional progress callback)
// Returns a live controller you keep for streaming + e-stop.
export async function bringUp(io, opts = {}) {
  const ids = opts.ids || [1, 2, 3, 4, 5, 6];       // SO-101: 6 servos (5 arm joints + gripper)
  const say = (m) => { if (io.status) io.status(m); };
  const found = [];

  say('scanning bus…');
  for (const id of ids) {
    const reply = await io.query(pingFrame(id), { timeout: opts.pingTimeout || 60 });
    const st = reply && parseStatus(reply);
    if (st && st.ok && st.id === id) found.push(id);
  }
  if (!found.length) throw new Error('no servos answered on the bus — check power, wiring, baud (1 Mbps), and IDs.');
  say('found servos: ' + found.join(', '));

  // health read + EEPROM angle limits (safe bounds)
  const homes = {}, mins = {}, maxs = {}, health = {};
  for (const id of found) {
    const pos = await readWord(io, id, REG.PRESENT_POSITION);
    const lo = await readWord(io, id, REG.MIN_ANGLE);
    const hi = await readWord(io, id, REG.MAX_ANGLE);
    if (pos != null) homes[id] = pos;
    if (lo != null && hi != null && hi > lo) { mins[id] = lo; maxs[id] = hi; }
    health[id] = { pos };
  }

  // torque OFF so the operator can hand-pose the arm to its home/rest pose
  say('torque OFF — move the arm to its home pose, then confirm.');
  for (const id of found) await io.send(torqueFrame(id, false));
  if (opts.confirmHome) await opts.confirmHome();     // UI awaits the operator; skipped in headless

  // capture home from present position after the operator posed it
  for (const id of found) { const p = await readWord(io, id, REG.PRESENT_POSITION); if (p != null) homes[id] = p; }

  const calibration = makeCalibration(found, {
    homes, mins, maxs, safeSpan: opts.safeSpan != null ? opts.safeSpan : 700, inverts: opts.inverts,
  });

  // gentle first motion: low acceleration + capped speed BEFORE torque-on
  const acc = opts.acc != null ? opts.acc : 10;        // gentle ramp
  const speed = opts.speed != null ? opts.speed : 400; // conservative cap (0 would be full speed)
  for (const id of found) { await io.send(accelFrame(id, acc)); await io.send(speedFrame(id, speed)); }

  say('torque ON (gentle) — moving to home.');
  for (const id of found) await io.send(torqueFrame(id, true));
  await io.send(syncGoalFrame(found.map(() => 0.5), calibration.map((c) => ({ ...c, min: c.home, max: c.home }))));

  return {
    calibration, found, health,
    // stream a normalized actuator vector out to the calibrated bus (safe-clamped)
    stream: (normVec) => io.send(syncGoalFrame(normVec, calibration)),
    // one-call safe shutdown: torque OFF every servo (arm goes free / limp)
    estop: async () => { for (const id of found) await io.send(torqueFrame(id, false)); say('E-STOP — torque OFF.'); },
  };
}

// read a 2-byte register via a status reply; returns a number or null on no/short reply.
async function readWord(io, id, addr) {
  const reply = await io.query(readFrame(id, addr, 2), { timeout: 60 });
  const st = reply && parseStatus(reply);
  if (!st || !st.ok || st.params.length < 2) return null;
  return st.params[0] | (st.params[1] << 8);
}
