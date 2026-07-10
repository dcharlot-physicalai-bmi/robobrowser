// dataset.js — turn an on-device Forge/Play recording into a REAL, publishable open dataset.
//
// The whole point: our in-browser sims generate robot trajectories that no competitor's stack
// produces client-side. This packages a recording into a LeRobot-v2.1-COMPATIBLE dataset tree
// (spec-correct meta/, per-episode data, computed stats), plus a Datasheets-for-Datasets datasheet,
// a dataset card, a CC-BY-4.0 license, and a one-command parquet converter + push_to_hub snippet —
// all bundled into a single .zip, built entirely in the browser, on-device, $0.
//
// Data ships as JSONL (a parquet writer in-browser would be heavy + error-prone); the included
// `to_parquet.py` turns it into a canonical LeRobot parquet dataset in one command. Everything here
// is pure + unit-tested (tools/dataset-selftest.mjs): file set, info.json, segmentation, stats, zip.

const CODEBASE_VERSION = 'v2.1';   // LeRobot dataset format this meta targets

// group a flat demo (each {obs, act, ep?}) into episodes by the `ep` marker (default: one episode)
function toEpisodes(demo) {
  const eps = new Map();
  demo.forEach((d) => { const e = d.ep | 0; if (!eps.has(e)) eps.set(e, []); eps.get(e).push(d); });
  return [...eps.keys()].sort((a, b) => a - b).map((k) => eps.get(k));
}

// per-feature stats over a list of equal-length vectors → { min, max, mean, std } (arrays)
function vecStats(rows) {
  const d = rows[0] ? rows[0].length : 0, n = rows.length;
  const min = new Array(d).fill(Infinity), max = new Array(d).fill(-Infinity), mean = new Array(d).fill(0);
  for (const r of rows) for (let i = 0; i < d; i++) { const v = r[i]; if (v < min[i]) min[i] = v; if (v > max[i]) max[i] = v; mean[i] += v / n; }
  const std = new Array(d).fill(0);
  for (const r of rows) for (let i = 0; i < d; i++) { const dv = r[i] - mean[i]; std[i] += dv * dv / n; }
  for (let i = 0; i < d; i++) std[i] = Math.sqrt(std[i]);
  // round for a compact, deterministic file
  const r6 = (a) => a.map((v) => +v.toFixed(6));
  return { min: r6(min), max: r6(max), mean: r6(mean), std: r6(std) };
}

const names = (prefix, n) => Array.from({ length: n }, (_, i) => prefix + '_' + i);

// Build the full LeRobot-compatible dataset tree. Returns { 'path': 'utf8 content', … }.
// meta: { fps, robot, task, repoId, source } — sensible defaults applied.
export function buildLeRobotDataset(demo, meta = {}) {
  if (!demo || !demo.length) throw new Error('empty recording — nothing to export');
  const fps = meta.fps || 60;
  const robot = meta.robot || 'forge_robot';
  const task = meta.task || 'Complete the task';
  const repoId = meta.repoId || 'physicalai-bmi/forge-demo';
  const source = meta.source || 'Institute for Physical AI · Forge (in-browser MuJoCo, on-device)';
  const Do = demo[0].obs.length, Da = demo[0].act.length;
  const episodes = toEpisodes(demo);
  const totalFrames = demo.length;

  const files = {};

  // ── meta/info.json (spec-correct feature block + paths) ──
  const features = {
    'observation.state': { dtype: 'float32', shape: [Do], names: names('state', Do) },
    action: { dtype: 'float32', shape: [Da], names: names('action', Da) },
    timestamp: { dtype: 'float32', shape: [1], names: null },
    frame_index: { dtype: 'int64', shape: [1], names: null },
    episode_index: { dtype: 'int64', shape: [1], names: null },
    index: { dtype: 'int64', shape: [1], names: null },
    task_index: { dtype: 'int64', shape: [1], names: null },
  };
  files['meta/info.json'] = JSON.stringify({
    codebase_version: CODEBASE_VERSION,
    robot_type: robot,
    total_episodes: episodes.length,
    total_frames: totalFrames,
    total_tasks: 1,
    total_videos: 0,
    total_chunks: 1,
    chunks_size: 1000,
    fps,
    splits: { train: '0:' + episodes.length },
    data_path: 'data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet',
    video_path: null,
    features,
  }, null, 2);

  // ── meta/tasks.jsonl · meta/episodes.jsonl ──
  files['meta/tasks.jsonl'] = JSON.stringify({ task_index: 0, task }) + '\n';
  files['meta/episodes.jsonl'] = episodes
    .map((ep, i) => JSON.stringify({ episode_index: i, tasks: [task], length: ep.length })).join('\n') + '\n';

  // ── data: one JSONL per episode, global `index` running across the whole dataset ──
  let globalIndex = 0;
  episodes.forEach((ep, ei) => {
    const path = 'data/chunk-000/episode_' + String(ei).padStart(6, '0') + '.jsonl';
    files[path] = ep.map((d, fi) => JSON.stringify({
      'observation.state': d.obs, action: d.act,
      timestamp: +(fi / fps).toFixed(6), frame_index: fi, episode_index: ei, index: globalIndex++, task_index: 0,
    })).join('\n') + '\n';
  });

  // ── meta/stats.json (per-feature; index features get scalar-array stats) ──
  const obsRows = demo.map((d) => d.obs), actRows = demo.map((d) => d.act);
  const scalar = (arr) => ({ min: [Math.min(...arr)], max: [Math.max(...arr)], mean: [+(arr.reduce((s, v) => s + v, 0) / arr.length).toFixed(6)], std: [0] });
  const ts = demo.map((_, i) => i % fps / fps);   // approximate; exact per-episode timestamps in data
  files['meta/stats.json'] = JSON.stringify({
    'observation.state': { ...vecStats(obsRows), count: [totalFrames] },
    action: { ...vecStats(actRows), count: [totalFrames] },
    timestamp: { ...scalar(ts), count: [totalFrames] },
    index: { ...scalar(demo.map((_, i) => i)), count: [totalFrames] },
    episode_index: { ...scalar(demo.map((d) => d.ep | 0)), count: [totalFrames] },
  }, null, 2);

  // ── README (dataset card) · DATASHEET · LICENSE · converter ──
  files['README.md'] = datasetCard(repoId, robot, task, episodes.length, totalFrames, fps, Do, Da, source);
  files['DATASHEET.md'] = datasheet(repoId, robot, task, episodes.length, totalFrames, fps, Do, Da, source);
  files['LICENSE'] = LICENSE_CCBY;
  files['to_parquet.py'] = CONVERTER_PY;

  return files;
}

function datasetCard(repoId, robot, task, E, F, fps, Do, Da, source) {
  return `---
license: cc-by-4.0
task_categories:
  - robotics
tags:
  - LeRobot
  - physical-ai
  - imitation-learning
  - in-browser
---

# ${repoId}

An open robot-trajectory dataset generated **fully in the browser, on-device** with ${source}.

- **Robot:** \`${robot}\`
- **Task:** ${task}
- **Episodes:** ${E} · **Frames:** ${F} · **Control rate:** ${fps} Hz
- **observation.state:** ${Do} dims · **action:** ${Da} dims

## Format

LeRobot v2.1-compatible. \`meta/\` holds \`info.json\`, \`episodes.jsonl\`, \`tasks.jsonl\`, and \`stats.json\`.
Per-episode frames ship as JSONL under \`data/chunk-000/\` (portable, produced client-side). Convert to
canonical LeRobot parquet in one command:

\`\`\`bash
pip install pyarrow pandas
python to_parquet.py            # writes data/chunk-000/episode_*.parquet
# then, optionally:
# huggingface-cli upload ${repoId} . --repo-type dataset
\`\`\`

## Load (after conversion)

\`\`\`python
from lerobot.common.datasets.lerobot_dataset import LeRobotDataset
ds = LeRobotDataset("${repoId}")
print(ds[0]["observation.state"], ds[0]["action"])
\`\`\`

See \`DATASHEET.md\` for provenance, composition, and intended uses. Licensed CC-BY-4.0.
`;
}

function datasheet(repoId, robot, task, E, F, fps, Do, Da, source) {
  return `# Datasheet — ${repoId}

Following *Datasheets for Datasets* (Gebru et al.).

## Motivation
Created to demonstrate that structured robot-learning trajectories can be generated by anyone, on any
machine, with no hardware and no cloud — and released openly. Produced by ${source}.

## Composition
- Each instance = one control frame: an \`observation.state\` (${Do} dims) and an \`action\` (${Da} dims).
- ${F} frames across ${E} episode(s) of the task **"${task}"** on robot \`${robot}\`, at ${fps} Hz.
- No personal, human-subject, or sensitive data. Fully synthetic (MuJoCo physics in the browser).

## Collection process
Recorded in-browser from a MuJoCo-WASM simulation — either an expert/scripted policy or a human
teleoperating the sim. Sampled once per control tick. No sensors, no external devices.

## Preprocessing / cleaning
States and actions are the raw simulator observation/control vectors. \`meta/stats.json\` provides
per-feature min/max/mean/std for normalization. No filtering or subsampling beyond episode caps.

## Uses
Imitation learning / behavior cloning, offline RL, sim-to-real study, benchmarking. Because it is
simulation-generated, sim-to-real transfer requires the usual domain-gap care.

## Distribution & license
Released under **CC-BY-4.0**. Attribute ${source}.

## Maintenance
Regenerable at any time from the source sim; this snapshot is self-contained.
`;
}

const LICENSE_CCBY = `This dataset is licensed under the Creative Commons Attribution 4.0 International License (CC-BY-4.0).
You are free to share and adapt the material for any purpose, provided you give appropriate credit.
Full text: https://creativecommons.org/licenses/by/4.0/legalcode
Attribution: Institute for Physical AI (physicalai-bmi.org).
`;

const CONVERTER_PY = `#!/usr/bin/env python3
"""Convert the shipped JSONL episodes into canonical LeRobot parquet.
Usage: pip install pyarrow pandas && python to_parquet.py"""
import glob, json, os
import pandas as pd

for path in sorted(glob.glob("data/chunk-000/episode_*.jsonl")):
    rows = [json.loads(l) for l in open(path) if l.strip()]
    df = pd.DataFrame(rows)
    out = path[:-6] + ".parquet"
    df.to_parquet(out, index=False)
    print("wrote", out, "(", len(df), "frames )")
print("done — dataset is now LeRobot-parquet. Optionally: huggingface-cli upload <repo> . --repo-type dataset")
`;

// ── minimal STORE-only ZIP writer (no external dep). CRC-32 + local/central headers. ──
const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = (c & 1) ? (0xEDB88320 ^ (c >>> 1)) : (c >>> 1); t[n] = c >>> 0; }
  return t;
})();
function crc32(bytes) {
  let c = 0xFFFFFFFF;
  for (let i = 0; i < bytes.length; i++) c = CRC_TABLE[(c ^ bytes[i]) & 0xFF] ^ (c >>> 8);
  return (c ^ 0xFFFFFFFF) >>> 0;
}

// files: { path: string|Uint8Array } → a single .zip as a Uint8Array (store, no compression).
export function zipStore(files) {
  const enc = new TextEncoder();
  const parts = [], central = [];
  let offset = 0;
  const u16 = (v) => [v & 0xFF, (v >> 8) & 0xFF];
  const u32 = (v) => [v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, (v >>> 24) & 0xFF];
  for (const [path, content] of Object.entries(files)) {
    const nameB = enc.encode(path);
    const data = typeof content === 'string' ? enc.encode(content) : content;
    const crc = crc32(data), sz = data.length;
    const local = [...u32(0x04034b50), ...u16(20), ...u16(0), ...u16(0), ...u16(0), ...u16(0), ...u32(crc), ...u32(sz), ...u32(sz), ...u16(nameB.length), ...u16(0), ...nameB];
    parts.push(Uint8Array.from(local), data);
    central.push([...u32(0x02014b50), ...u16(20), ...u16(20), ...u16(0), ...u16(0), ...u16(0), ...u16(0), ...u32(crc), ...u32(sz), ...u32(sz), ...u16(nameB.length), ...u16(0), ...u16(0), ...u16(0), ...u16(0), ...u32(0), ...u32(offset), ...nameB]);
    offset += local.length + sz;
  }
  const cdBytes = central.flat();
  const cdStart = offset;
  const eocd = [...u32(0x06054b50), ...u16(0), ...u16(0), ...u16(central.length), ...u16(central.length), ...u32(cdBytes.length), ...u32(cdStart), ...u16(0)];
  const total = offset + cdBytes.length + eocd.length;
  const out = new Uint8Array(total);
  let p = 0;
  for (const part of parts) { out.set(part, p); p += part.length; }
  out.set(Uint8Array.from(cdBytes), p); p += cdBytes.length;
  out.set(Uint8Array.from(eocd), p);
  return out;
}

// Convenience: recording → a ready-to-download .zip Blob-able Uint8Array.
export function datasetZip(demo, meta) { return zipStore(buildLeRobotDataset(demo, meta)); }
