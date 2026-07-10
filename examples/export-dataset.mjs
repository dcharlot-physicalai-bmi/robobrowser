// export-dataset.mjs — build a publishable LeRobot dataset from a recording and write the .zip.
// Run: node examples/export-dataset.mjs   → writes forge-demo-dataset.zip
import { writeFileSync } from 'node:fs';
import { datasetZip, buildLeRobotDataset } from '../src/dataset.js';

// A recording is an array of frames: { obs:number[], act:number[], ep?:number }. `ep` tags the
// episode (omit for a single-episode recording). Here: 2 episodes of a 6-DoF arm.
const demo = [];
[120, 90].forEach((len, ep) => {
  for (let i = 0; i < len; i++) {
    demo.push({
      obs: Array.from({ length: 14 }, (_, k) => Math.sin(i * 0.05 + k)),   // observation.state
      act: Array.from({ length: 6 }, (_, k) => 0.01 * i * (k + 1)),        // action
      ep,
    });
  }
});

const meta = { fps: 60, robot: 'forge_arm', task: 'Stack the blocks', repoId: 'you/forge-arm-demo' };
const info = JSON.parse(buildLeRobotDataset(demo, meta)['meta/info.json']);
console.log(`dataset: ${info.total_episodes} episodes, ${info.total_frames} frames, ` +
            `obs ${info.features['observation.state'].shape[0]} / act ${info.features.action.shape[0]}`);

writeFileSync('forge-demo-dataset.zip', datasetZip(demo, meta));
console.log('wrote forge-demo-dataset.zip — unzip it, then: python to_parquet.py');
