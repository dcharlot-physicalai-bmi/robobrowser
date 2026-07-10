// dataset-selftest.mjs — verify the LeRobot dataset export end-to-end, no browser.
// Checks: full file set, spec-correct info.json, episode segmentation by `ep`, stats correctness,
// global monotonic `index`, and ZIP integrity (re-parse the local headers + verify every CRC-32).
// Run: node tools/dataset-selftest.mjs

import { buildLeRobotDataset, zipStore, datasetZip } from '../src/dataset.js';

let pass = 0, fail = 0;
const ok = (name, cond) => { if (cond) pass++; else { fail++; console.log('FAIL ' + name); } };

// synthetic recording: 3 episodes (lengths 50, 40, 60), obs dim 4, act dim 2
const demo = [];
[50, 40, 60].forEach((len, ep) => {
  for (let i = 0; i < len; i++) demo.push({ obs: [ep, i, Math.sin(i), i * 0.1], act: [i * 0.01, -i * 0.02], ep });
});
const meta = { fps: 50, robot: 'forge_arm', task: 'Stack the blocks', repoId: 'physicalai-bmi/forge-arm-demo' };
const files = buildLeRobotDataset(demo, meta);

// ── file set ──
['meta/info.json', 'meta/tasks.jsonl', 'meta/episodes.jsonl', 'meta/stats.json',
 'data/chunk-000/episode_000000.jsonl', 'data/chunk-000/episode_000001.jsonl', 'data/chunk-000/episode_000002.jsonl',
 'README.md', 'DATASHEET.md', 'LICENSE', 'to_parquet.py'].forEach((f) => ok('has ' + f, !!files[f]));

// ── info.json ──
const info = JSON.parse(files['meta/info.json']);
ok('codebase_version v2.1', info.codebase_version === 'v2.1');
ok('total_episodes 3', info.total_episodes === 3);
ok('total_frames 150', info.total_frames === 150);
ok('fps 50', info.fps === 50);
ok('robot_type', info.robot_type === 'forge_arm');
ok('splits train 0:3', info.splits.train === '0:3');
ok('obs shape [4]', info.features['observation.state'].shape[0] === 4);
ok('act shape [2]', info.features.action.shape[0] === 2);
ok('obs names len 4', info.features['observation.state'].names.length === 4);
ok('index feature int64', info.features.index.dtype === 'int64');
ok('data_path parquet', /parquet$/.test(info.data_path));

// ── episodes.jsonl segmentation ──
const eps = files['meta/episodes.jsonl'].trim().split('\n').map((l) => JSON.parse(l));
ok('3 episode lines', eps.length === 3);
ok('episode lengths 50/40/60', eps[0].length === 50 && eps[1].length === 40 && eps[2].length === 60);
ok('episode tasks set', eps[0].tasks[0] === 'Stack the blocks');

// ── tasks.jsonl ──
const tasks = files['meta/tasks.jsonl'].trim().split('\n').map((l) => JSON.parse(l));
ok('one task index 0', tasks.length === 1 && tasks[0].task_index === 0 && tasks[0].task === 'Stack the blocks');

// ── data rows: correct count, global monotonic index, per-episode frame_index ──
const ep1 = files['data/chunk-000/episode_000001.jsonl'].trim().split('\n').map((l) => JSON.parse(l));
ok('episode 1 has 40 rows', ep1.length === 40);
ok('episode 1 frame_index resets to 0', ep1[0].frame_index === 0);
ok('episode 1 index continues from 50', ep1[0].index === 50);   // 50 frames in episode 0 came first
ok('episode 1 episode_index=1', ep1[0].episode_index === 1);
ok('row carries obs+action', ep1[5]['observation.state'].length === 4 && ep1[5].action.length === 2);
ok('timestamp = frame/fps', Math.abs(ep1[10].timestamp - 10 / 50) < 1e-9);
// global index monotonic across all data files
let all = [];
for (let e = 0; e < 3; e++) all = all.concat(files['data/chunk-000/episode_' + String(e).padStart(6, '0') + '.jsonl'].trim().split('\n').map((l) => JSON.parse(l)));
ok('total data rows 150', all.length === 150);
ok('global index 0..149 monotonic', all.every((r, i) => r.index === i));

// ── stats.json ──
const stats = JSON.parse(files['meta/stats.json']);
ok('stats has observation.state', !!stats['observation.state']);
ok('stats min/max/mean/std arrays len 4', ['min', 'max', 'mean', 'std'].every((k) => stats['observation.state'][k].length === 4));
// obs[0] = ep index ∈ {0,1,2}: min 0, max 2
ok('obs[0] min 0', stats['observation.state'].min[0] === 0);
ok('obs[0] max 2', stats['observation.state'].max[0] === 2);
ok('stats count = total frames', stats['observation.state'].count[0] === 150);
// action[0] = i*0.01, max over the longest episode (60) → 0.59
ok('action[0] max ~0.59', Math.abs(stats.action.max[0] - 0.59) < 1e-6);

// ── empty recording throws ──
let threw = false; try { buildLeRobotDataset([]); } catch (_) { threw = true; }
ok('empty recording rejected', threw);

// ── ZIP integrity: parse local headers, verify CRC-32 of every entry ──
const zip = zipStore(files);
ok('zip is Uint8Array', zip instanceof Uint8Array && zip.length > 0);
ok('zip has EOCD signature', findU32(zip, 0x06054b50) >= 0);
const CRC_TABLE = (() => { const t = new Uint32Array(256); for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = (c & 1) ? (0xEDB88320 ^ (c >>> 1)) : (c >>> 1); t[n] = c >>> 0; } return t; })();
const crc32 = (b) => { let c = 0xFFFFFFFF; for (let i = 0; i < b.length; i++) c = CRC_TABLE[(c ^ b[i]) & 0xFF] ^ (c >>> 8); return (c ^ 0xFFFFFFFF) >>> 0; };
// unsigned 32-bit read (arithmetic, not bitwise — `|` would truncate high-bit CRCs to signed int32)
const rd = (o) => zip[o] + zip[o + 1] * 256 + zip[o + 2] * 65536 + zip[o + 3] * 16777216;
let p = 0, entries = 0, crcOk = 0;
while (rd(p) === 0x04034b50) {
  const crc = rd(p + 14), csz = rd(p + 18), nlen = zip[p + 26] | (zip[p + 27] << 8), elen = zip[p + 28] | (zip[p + 29] << 8);
  const dataStart = p + 30 + nlen + elen;
  const data = zip.slice(dataStart, dataStart + csz);
  if (crc32(data) === crc) crcOk++;
  entries++; p = dataStart + csz;
}
ok('zip: all ' + Object.keys(files).length + ' entries present', entries === Object.keys(files).length);
ok('zip: every entry CRC-32 valid', crcOk === entries && entries > 0);

function findU32(buf, sig) { for (let i = 0; i + 4 <= buf.length; i++) { if ((buf[i] | (buf[i + 1] << 8) | (buf[i + 2] << 16) | (buf[i + 3] * 0x1000000)) === sig) return i; } return -1; }

// datasetZip convenience matches zipStore
ok('datasetZip == zipStore', datasetZip(demo, meta).length === zip.length);

console.log('\ndataset-selftest: ' + pass + ' passed, ' + fail + ' failed');
process.exit(fail ? 1 : 0);
