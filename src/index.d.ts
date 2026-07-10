// Type declarations for @physicalai-bmi/robobrowser (hand-written; the implementation is plain JS).

// ── hwbridge ──
export interface Target {
  id: string; group: string; label: string;
  transport: 'serial' | 'ble' | 'ws'; codec: string;
  baud?: number; url?: string; protocol?: string; firmware?: string; setup?: string;
}
export interface Bridge {
  targets(): Target[];
  setTarget(id: string): Target;
  getTarget(): Target;
  transportSupported(): boolean;
  connected(): boolean;
  connect(cfg?: { url?: string; protocol?: string; channels?: number }): Promise<boolean>;
  /** encode + push actuator commands; returns the wire monitor text (or null if not connected) */
  send(ctrl: number[], ranges: [number, number][], opts?: { ids?: number[] }): Promise<string | null>;
  disconnect(): Promise<void>;
  /** io object for request/response protocol layers (Feetech bring-up) */
  hwio(status?: (m: string) => void): HwIo;
}
export interface HwIo {
  send(bytes: Uint8Array): Promise<void>;
  query(bytes: Uint8Array, opts?: { timeout?: number }): Promise<Uint8Array>;
  status(m: string): void;
}
export function makeBridge(): Bridge;
export const TARGETS: Target[];
export const CODECS: Record<string, { label: string; binary: boolean; baud?: number; encode(t: number[], opts?: any): { data: Uint8Array | string; text: string }; init?(cfg?: any): Uint8Array }>;
export function normalize(ctrl: number[], ranges: [number, number][]): number[];
export function encodeFrame(ctrl: number[], ranges: [number, number][]): Uint8Array;
export function hwSupported(): boolean;
export function hwSupportedAny(): boolean;
export function firmwareSketch(): string;

// ── feetech (SO-101 bring-up) ──
export interface CalibrationEntry { id: number; home: number; min: number; max: number; invert: boolean; }
export interface StatusReply { ok: boolean; id?: number; err?: number; params?: number[]; reason?: string; }
export interface So101 {
  calibration: CalibrationEntry[];
  found: number[];
  health: Record<number, { pos: number | null }>;
  stream(normVec: number[]): Promise<void>;
  estop(): Promise<void>;
}
export function bringUp(io: HwIo, opts?: {
  ids?: number[]; safeSpan?: number; acc?: number; speed?: number; pingTimeout?: number;
  inverts?: Record<number, boolean>; confirmHome?: () => Promise<void>;
}): Promise<So101>;
export function makeCalibration(ids: number[], opts?: any): CalibrationEntry[];
export function syncGoalFrame(normVec: number[], calibration: CalibrationEntry[]): Uint8Array;
export function parseStatus(bytes: Uint8Array | number[]): StatusReply;

// ── dataset (LeRobot export) ──
export interface DemoFrame { obs: number[]; act: number[]; ep?: number; }
export interface DatasetMeta { fps?: number; robot?: string; task?: string; repoId?: string; source?: string; }
/** full LeRobot-v2.1 dataset tree as { path: contentString } */
export function buildLeRobotDataset(demo: DemoFrame[], meta?: DatasetMeta): Record<string, string>;
export function datasetZip(demo: DemoFrame[], meta?: DatasetMeta): Uint8Array;
export function zipStore(files: Record<string, string | Uint8Array>): Uint8Array;

// ── namespaces ──
export * as hw from './hwbridge.js';
export * as feetech from './feetech-bringup.js';
export * as dataset from './dataset.js';
