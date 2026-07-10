// stream-to-hardware.mjs — show the encode path for every target WITHOUT a device (the codecs are
// pure, so this runs in plain Node). In a browser you'd `await bridge.connect()` then `bridge.send`.
// Run: node examples/stream-to-hardware.mjs
import { TARGETS, CODECS, normalize, encodeFrame } from '../src/hwbridge.js';

// a fake 6-DoF sim command + each actuator's [lo,hi] control range
const ctrl = [0.5, -0.3, 0.9, 0.0, -1.0, 0.25];
const ranges = ctrl.map(() => [-1, 1]);

console.log('registry:', TARGETS.length, 'targets\n');

// the default PWM wire frame the microcontroller firmware parses (pwm-text is ASCII → a string)
console.log('pwm-text frame:', String(encodeFrame(ctrl, ranges)).trim());

// what each codec would put on the wire for this command
const norm = normalize(ctrl, ranges);
for (const id of ['maestro', 'feetech-scs', 'dynamixel2', 'ssc32']) {
  const { text } = CODECS[id].encode(norm, {});
  console.log(`${id.padEnd(12)} → ${text}`);
}

// In a browser:
//   import { makeBridge } from '@physicalai-bmi/robobrowser';
//   const bridge = makeBridge();
//   bridge.setTarget('feetech');          // pick any TARGETS[].id
//   await bridge.connect();               // Web Serial / BLE / WebSocket (needs a user gesture)
//   requestAnimationFrame(function loop() { bridge.send(ctrl, ranges); requestAnimationFrame(loop); });
