// feetech-selftest.mjs — hardware-free verification of the SO-101 Feetech bring-up layer.
// Two levels of proof, neither needs a servo or a browser:
//   1) GOLDEN VECTORS — every frame builder is checked byte-for-byte against the documented
//      Feetech STS Protocol-0 control table (hand-computed expected bytes).
//   2) MOCK BUS LOOPBACK — a simulated 6-servo bus answers PING/READ and records WRITEs, then the
//      real bringUp() sequence runs against it and we assert it scans, captures home, enables torque
//      with gentle limits, and that streaming stays inside each joint's safe bounds.
// Run: node tools/feetech-selftest.mjs   (exits non-zero on any failure)

import {
  frame, pingFrame, readFrame, writeByte, writeWord, torqueFrame, goalFrame, speedFrame, accelFrame,
  checksum, parseStatus, makeCalibration, normToTick, syncGoalFrame, bringUp, REG, INST,
} from '../src/feetech-bringup.js';

let pass = 0, fail = 0;
const hx = (u8) => Array.from(u8).map((b) => b.toString(16).padStart(2, '0')).join(' ');
function eq(name, got, want) {
  const g = Array.isArray(got) || got instanceof Uint8Array ? hx(got) : String(got);
  const w = Array.isArray(want) || want instanceof Uint8Array ? hx(want) : String(want);
  if (g === w) { pass++; /* console.log('ok  ' + name); */ }
  else { fail++; console.log('FAIL ' + name + '\n   got : ' + g + '\n   want: ' + w); }
}
function ok(name, cond) { if (cond) pass++; else { fail++; console.log('FAIL ' + name); } }

// ── 1 · GOLDEN VECTORS ──────────────────────────────────────────────────────────────────────────
// checksum = (~(ID+LEN+INST+Σparams))&0xFF ; frame = FF FF ID LEN INST params CHK ; LEN = nparams+2
eq('PING id1',            pingFrame(1),           [0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB]);
eq('READ pos id1 (2B)',   readFrame(1, REG.PRESENT_POSITION, 2), [0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE]);
eq('TORQUE on id1',       torqueFrame(1, true),   [0xFF, 0xFF, 0x01, 0x04, 0x03, 0x28, 0x01, 0xCE]);
eq('TORQUE off id1',      torqueFrame(1, false),  [0xFF, 0xFF, 0x01, 0x04, 0x03, 0x28, 0x00, 0xCF]);
eq('GOAL 2048 id1',       goalFrame(1, 2048),     [0xFF, 0xFF, 0x01, 0x05, 0x03, 0x2A, 0x00, 0x08, 0xC4]);
eq('WRITEBYTE acc id3=10',accelFrame(3, 10),      [0xFF, 0xFF, 0x03, 0x04, 0x03, 0x29, 0x0A, 0xC2]);
eq('SPEED 400 id2',       speedFrame(2, 400),     writeWord(2, REG.GOAL_SPEED, 400));
ok('checksum PING',       checksum([0x01, 0x02, 0x01]) === 0xFB);
ok('INST constants',      INST.PING === 1 && INST.READ === 2 && INST.WRITE === 3 && INST.SYNC_WRITE === 0x83);

// clamp safety on raw builders
eq('GOAL over-range clamps', goalFrame(1, 99999), goalFrame(1, 4095));
eq('GOAL negative clamps',   goalFrame(1, -5),    goalFrame(1, 0));

// ── 2 · STATUS PARSING ──────────────────────────────────────────────────────────────────────────
function statusFrame(id, err, params = []) {
  const len = params.length + 2, core = [id, len, err, ...params];
  return Uint8Array.from([0xFF, 0xFF, ...core, checksum(core)]);
}
{
  const p = parseStatus(statusFrame(1, 0, []));
  ok('parse PING reply ok', p.ok && p.id === 1 && p.err === 0 && p.params.length === 0);
  const r = parseStatus(statusFrame(4, 0, [0x00, 0x08]));       // present position 2048
  ok('parse READ reply', r.ok && r.id === 4 && (r.params[0] | (r.params[1] << 8)) === 2048);
  const g = statusFrame(2, 0, [0x11]); g[g.length - 1] ^= 0xFF;  // corrupt checksum
  ok('parse rejects bad checksum', parseStatus(g).ok === false);
  ok('parse skips leading garbage', parseStatus(Uint8Array.from([0x00, 0xAB, ...statusFrame(5, 0, [])])).id === 5);
  ok('parse handles short frame', parseStatus(Uint8Array.from([0xFF, 0xFF, 0x01])).ok === false);
}

// ── 3 · CALIBRATION + SAFE MAPPING ──────────────────────────────────────────────────────────────
{
  const cal = makeCalibration([1], { homes: { 1: 2048 }, mins: { 1: 1000 }, maxs: { 1: 3000 } })[0];
  eq('normToTick 0 → min',   normToTick(0, cal),   1000);
  eq('normToTick 1 → max',   normToTick(1, cal),   3000);
  eq('normToTick .5 → mid',  normToTick(0.5, cal), 2000);
  eq('normToTick clamps <0', normToTick(-9, cal),  1000);
  eq('normToTick clamps >1', normToTick(9, cal),   3000);
  const inv = makeCalibration([1], { homes: { 1: 2048 }, mins: { 1: 1000 }, maxs: { 1: 3000 }, inverts: { 1: true } })[0];
  eq('inverted 0 → max',     normToTick(0, inv),   3000);
  eq('inverted 1 → min',     normToTick(1, inv),   1000);

  // a full sync-goal frame is structurally identical to the base codec SYNC_WRITE and never exceeds limits
  const cal6 = makeCalibration([1, 2, 3, 4, 5, 6], { safeSpan: 500, home: 2048 });
  const f = syncGoalFrame([9, 9, 9, 9, 9, 9], cal6);   // all commands over-range → every tick == max (2548)
  const p = parseStatus; void p;
  ok('sync frame header', f[0] === 0xFF && f[1] === 0xFF && f[2] === 0xFE && f[4] === INST.SYNC_WRITE);
  // body layout: FF FF FE LEN 83 ADDR L | id lo hi |… → first servo's tick bytes are f[8],f[9].
  // over-range command clamps to safe max 2548 (2048+500) = 0x09F4 → LE = F4 09.
  ok('sync clamps to safe max', f[7] === 1 && f[8] === 0xF4 && f[9] === 0x09);
  // checksum valid over the whole sync frame
  const core = Array.from(f.slice(2, f.length - 1));
  ok('sync checksum valid', checksum(core) === f[f.length - 1]);
}

// ── 4 · MOCK BUS LOOPBACK (full bring-up, no hardware) ──────────────────────────────────────────
async function runBringUp() {
  const IDS = [1, 2, 3, 4, 5, 6];
  // fake per-servo register file; present position unique per servo, EEPROM angle limits set
  const reg = new Map();
  for (const id of IDS) {
    const r = new Uint8Array(70);
    const home = 1800 + id * 40;                 // distinct home per joint
    r[REG.PRESENT_POSITION] = home & 0xFF; r[REG.PRESENT_POSITION + 1] = (home >> 8) & 0xFF;
    r[REG.MIN_ANGLE] = 300 & 0xFF; r[REG.MIN_ANGLE + 1] = (300 >> 8) & 0xFF;
    r[REG.MAX_ANGLE] = 3700 & 0xFF; r[REG.MAX_ANGLE + 1] = (3700 >> 8) & 0xFF;
    reg.set(id, r);
  }
  const writes = [];   // record every WRITE the sequence emits, for assertions
  function parseOut(bytes) {  // parse an OUTGOING single-servo frame → {id,inst,params}
    const b = Array.from(bytes); const id = b[2], len = b[3], inst = b[4];
    return { id, inst, params: b.slice(5, 5 + (len - 2)) };
  }
  const io = {
    status: () => {},
    async query(bytes) {
      const { id, inst, params } = parseOut(bytes);
      if (inst === INST.PING) return statusFrame(id, 0, []);
      if (inst === INST.READ) { const [addr, count] = params; const r = reg.get(id); if (!r) return new Uint8Array(); return statusFrame(id, 0, Array.from(r.slice(addr, addr + count))); }
      return new Uint8Array();
    },
    async send(bytes) {
      const { id, inst, params } = parseOut(bytes);
      if (id !== 0xFE && inst === INST.WRITE) { writes.push({ id, addr: params[0], data: params.slice(1) }); const r = reg.get(id); if (r) for (let i = 0; i < params.length - 1; i++) r[params[0] + i] = params[1 + i]; }
      else writes.push({ id, inst });   // sync-write / broadcast
    },
  };
  const ctrl = await bringUp(io, { ids: IDS, acc: 12, speed: 350 });
  ok('bringUp found all 6', ctrl.found.length === 6);
  ok('bringUp captured homes', ctrl.calibration.every((c) => c.home > 0));
  ok('bringUp used EEPROM limits', ctrl.calibration.every((c) => c.min === 300 && c.max === 3700));
  ok('torque enabled on every servo', IDS.every((id) => writes.some((w) => w.id === id && w.addr === REG.TORQUE_ENABLE && w.data[0] === 1)));
  ok('acceleration written', IDS.every((id) => writes.some((w) => w.id === id && w.addr === REG.ACCELERATION)));
  ok('speed cap written', IDS.every((id) => writes.some((w) => w.id === id && w.addr === REG.GOAL_SPEED)));
  // torque-off happened BEFORE torque-on (hand-pose window)
  const firstOff = writes.findIndex((w) => w.addr === REG.TORQUE_ENABLE && w.data && w.data[0] === 0);
  const firstOn = writes.findIndex((w) => w.addr === REG.TORQUE_ENABLE && w.data && w.data[0] === 1);
  ok('torque OFF precedes torque ON', firstOff >= 0 && firstOn >= 0 && firstOff < firstOn);

  // streaming stays safe: command all joints hard over-range, assert every emitted tick ≤ max limit
  let streamed = null;
  const io2 = { ...io, send: async (bytes) => { const b = Array.from(bytes); if (b[2] === 0xFE) streamed = b; } };
  await bringUp(io2, { ids: IDS }).then((c) => c.stream([9, 9, 9, 9, 9, 9]));
  // decode ticks from the sync frame: body after [FF FF FE LEN 83 ADDR L] then (id,lo,hi)*N
  const bodyStart = 7; let allSafe = true;
  for (let i = bodyStart; i + 2 < streamed.length - 1; i += 3) { const tick = streamed[i + 1] | (streamed[i + 2] << 8); if (tick > 3700) allSafe = false; }
  ok('streaming clamps to safe limits', allSafe);

  // e-stop torques everything off
  const offs = [];
  const io3 = { ...io, send: async (bytes) => { const { id, inst, params } = parseOut(bytes); if (inst === INST.WRITE && params[0] === REG.TORQUE_ENABLE && params[1] === 0) offs.push(id); } };
  const c3 = await bringUp(io3, { ids: IDS }); offs.length = 0; await c3.estop();
  ok('e-stop disables torque on all', IDS.every((id) => offs.includes(id)));
}

await runBringUp();

console.log('\nfeetech-selftest: ' + pass + ' passed, ' + fail + ' failed');
process.exit(fail ? 1 : 0);
