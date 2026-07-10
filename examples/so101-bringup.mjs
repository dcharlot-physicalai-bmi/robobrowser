// so101-bringup.mjs — run the SAFE SO-101 bring-up against a MOCK bus (no hardware), so you can see
// exactly what it emits: a scan, a home capture, gentle torque-on, and safe-clamped streaming.
// Run: node examples/so101-bringup.mjs
import { bringUp, pingFrame, readFrame, INST, REG, checksum } from '../src/feetech-bringup.js';

// A tiny simulated 6-servo Feetech bus. Real hardware replaces this with `bridge.hwio()`.
function mockBus() {
  const IDS = [1, 2, 3, 4, 5, 6];
  const reg = new Map();
  for (const id of IDS) {
    const r = new Uint8Array(70);
    const home = 1800 + id * 40;
    r[REG.PRESENT_POSITION] = home & 0xFF; r[REG.PRESENT_POSITION + 1] = (home >> 8) & 0xFF;
    r[REG.MIN_ANGLE] = 300 & 0xFF; r[REG.MIN_ANGLE + 1] = (300 >> 8) & 0xFF;
    r[REG.MAX_ANGLE] = 3700 & 0xFF; r[REG.MAX_ANGLE + 1] = (3700 >> 8) & 0xFF;
    reg.set(id, r);
  }
  const statusFrame = (id, params = []) => { const core = [id, params.length + 2, 0, ...params]; return Uint8Array.from([0xFF, 0xFF, ...core, checksum(core)]); };
  const parseOut = (b) => ({ id: b[2], inst: b[4], params: Array.from(b).slice(5, 5 + (b[3] - 2)) });
  return {
    status: (m) => console.log('  ·', m),
    async query(bytes) {
      const { id, inst, params } = parseOut(bytes);
      if (inst === INST.PING) return statusFrame(id);
      if (inst === INST.READ) { const [addr, n] = params; return statusFrame(id, Array.from(reg.get(id).slice(addr, addr + n))); }
      return new Uint8Array();
    },
    async send() { /* WRITEs (torque/accel/goal) applied on real hardware */ },
  };
}

const io = mockBus();
const arm = await bringUp(io, { ids: [1, 2, 3, 4, 5, 6] });   // confirmHome omitted → headless
console.log('found servos:', arm.found.join(', '));
console.log('calibration :', arm.calibration.map((c) => `#${c.id}[${c.min}..${c.max}]`).join(' '));
await arm.stream([0, 0.25, 0.5, 0.75, 1, 0.5]);               // safe-clamped goals
await arm.estop();                                            // torque off all
console.log('done — on real hardware this scans the bus, captures home, torques on gently, and streams.');
