# robobrowser

**Browser-native robotics — on-device, no backend, $0.**

Stream any simulation to real hardware, bring up a real LeRobot SO-101 safely, and export
publishable LeRobot datasets — all from the browser (or Node), with zero dependencies and no cloud.

Built and used in production by the [Institute for Physical AI](https://physicalai-bmi.org) in
[Forge](https://play.physicalai-bmi.org/forge), where students describe a robot, build a MuJoCo sim,
drive it, and stream it to real servos — no drivers, no accounts, no backend.

```bash
npm install @physicalai-bmi/robobrowser
```

Three composable, dependency-free pieces (use one or all):

| Module | What it does |
|---|---|
| `hwbridge` | A **driver registry** (TRANSPORT × CODEC × TARGET) that streams actuator commands to real hardware over Web Serial / Web Bluetooth / WebSocket. 17 targets: Arduino/ESP32/Pico/Teensy/micro:bit, Pololu Maestro, Lynxmotion SSC-32, ODrive (serial + CAN), **Feetech (LeRobot SO-100/101)**, Dynamixel, LEGO, ROS 2, MQTT, OSC. |
| `feetech` | A **safe bring-up** for a real SO-101 (6× Feetech STS3215): bus scan, register read/write, torque, **per-joint calibration + safe-clamped goals**, a scripted power-on (scan → capture home → gentle torque-on → move home), and one-call e-stop. |
| `dataset` | Turn a recording into a real, publishable **LeRobot v2.1** dataset (meta + per-episode data + stats + a Datasheets-for-Datasets datasheet + CC-BY license + a `to_parquet.py` converter), bundled as a `.zip` in-browser. |

## Stream a sim to hardware

```js
import { makeBridge } from '@physicalai-bmi/robobrowser';

const bridge = makeBridge();
bridge.setTarget('arduino');           // or 'feetech', 'maestro', 'ros2', 'lego', …
await bridge.connect();                // Web Serial / BLE / WebSocket (user gesture in the browser)

// each animation frame, push your sim's actuator commands (with each actuator's [lo,hi] range):
const monitorText = await bridge.send(ctrl, ranges);   // ctrl:number[]  ranges:[lo,hi][]
```

Every codec is a **pure function** (`normalized [0..1] → wire bytes`), unit-tested against the
documented protocol. See `TARGETS` for the full registry and per-target setup notes.

## Bring up a real SO-101 safely

```js
import { makeBridge } from '@physicalai-bmi/robobrowser';
import { bringUp } from '@physicalai-bmi/robobrowser/feetech';

const bridge = makeBridge(); bridge.setTarget('feetech'); await bridge.connect();

const arm = await bringUp(bridge.hwio(console.log), {
  ids: [1, 2, 3, 4, 5, 6],
  confirmHome: () => promptUserToPoseArmToHome(),   // your UI resolves this
});
// arm.calibration is captured; stream safe-clamped goals (never past a joint's limits):
await arm.stream(normalizedJointVector);
// …and always:
await arm.estop();                                   // torque off every servo
```

The bring-up **never** commands a joint past its limits, keeps torque off until after you pose the
arm to home, and applies a gentle acceleration + speed cap before the first motion. Protocol frames
are verified byte-for-byte; a physical servo actually moving requires the arm in hand.

## Export an open dataset

```js
import { datasetZip } from '@physicalai-bmi/robobrowser/dataset';

// demo: [{ obs:number[], act:number[], ep?:number }, …]  (ep tags the episode)
const zipBytes = datasetZip(demo, { fps: 60, robot: 'forge_arm', task: 'Stack the blocks',
                                    repoId: 'you/your-dataset' });
// download it, then convert to canonical LeRobot parquet:  python to_parquet.py
```

Produces the exact tree `huggingface-cli upload <repo> . --repo-type dataset` expects.

## Browser support

- **Web Serial** (USB targets): Chrome/Edge desktop over HTTPS.
- **Web Bluetooth** (BLE targets: ESP32-BLE, micro:bit, LEGO): Chrome/Edge over HTTPS.
- **WebSocket** (ROS 2 / MQTT / OSC): anywhere.
- The `dataset` and codec/frame builders are pure and run in **any** browser or in Node.

## Tests

```bash
npm test    # feetech bring-up (35 checks) + dataset export (46 checks), no hardware
```

## License

Apache-2.0. © Institute for Physical AI. These modules are also vendored in the live site under
`v2/public/assets/islands/lib/`; this package is the extracted, publishable form.
