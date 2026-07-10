// robobrowser — browser-native robotics, on-device, no backend, $0.
//
// Three composable, dependency-free pieces (each usable on its own, in a browser or Node):
//   • hwbridge  — a sim-to-real driver registry (TRANSPORT × CODEC × TARGET) that streams a
//                 simulation's actuator commands to real hardware over Web Serial / Web Bluetooth /
//                 WebSocket: Arduino/ESP32/Pico/Teensy/micro:bit, Pololu Maestro, Lynxmotion SSC-32,
//                 ODrive, Feetech (LeRobot SO-100/101), Dynamixel, LEGO, ROS 2, MQTT, OSC, and more.
//   • feetech   — a SAFE bring-up layer for a real LeRobot SO-101 (6× Feetech STS3215): scan, read,
//                 torque, per-joint calibration + safe-clamped goals, a scripted power-on, and e-stop.
//   • dataset   — turn an on-device recording into a real, publishable LeRobot-v2.1 dataset bundle
//                 (meta + per-episode data + stats + datasheet + CC-BY license + parquet converter),
//                 zipped in the browser with no dependency.
//
// Namespaced access (import { hw, feetech, dataset } from 'robobrowser') plus flat re-exports of the
// headline API below.

export * as hw from './hwbridge.js';
export * as feetech from './feetech-bringup.js';
export * as dataset from './dataset.js';

// Headline API, flat:
export { makeBridge, TARGETS, CODECS, normalize, encodeFrame, hwSupported, hwSupportedAny, firmwareSketch } from './hwbridge.js';
export { bringUp, makeCalibration, syncGoalFrame, parseStatus } from './feetech-bringup.js';
export { buildLeRobotDataset, datasetZip, zipStore } from './dataset.js';
