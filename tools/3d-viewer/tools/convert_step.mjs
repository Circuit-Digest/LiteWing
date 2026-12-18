#!/usr/bin/env node
// Convert STEP files to compact raw mesh JSON using occt-import-js.
// Usage: node convert_step.mjs <input.step> <output.json> [<input> <output> ...]
import fs from 'node:fs';
import path from 'node:path';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const occtimportjs = require('occt-import-js');

const args = process.argv.slice(2);
if (!args.length || args.length % 2 !== 0) {
  console.error('Usage: node convert_step.mjs <input.step> <output.json> [<input> <output> ...]');
  process.exit(2);
}

const occt = await occtimportjs();
for (let k = 0; k < args.length; k += 2) {
  const input = args[k];
  const output = args[k + 1];
  const content = new Uint8Array(fs.readFileSync(input));
  const t0 = Date.now();
  const result = occt.ReadStepFile(content, {
    linearUnit: 'millimeter',
    linearDeflectionType: 'bounding_box_ratio',
    linearDeflection: 0.002,
    angularDeflection: 0.25,
  });
  if (!result || !result.meshes) {
    console.error(`FAILED to convert ${input}`);
    process.exit(1);
  }
  const meshes = result.meshes.map((m) => {
    const rawP = m.attributes.position.array;
    const p = new Array(rawP.length);
    for (let i = 0; i < rawP.length; i++) p[i] = Math.round(rawP[i] * 1e4) / 1e4;
    return {
      name: m.name || '',
      color: m.color || null,
      p,
      i: Array.from(m.index.array),
    };
  });
  fs.mkdirSync(path.dirname(output), { recursive: true });
  fs.writeFileSync(output, JSON.stringify({ meshes }));
  let tris = 0;
  for (const m of meshes) tris += m.i.length / 3;
  console.log(`${path.basename(input)} -> ${meshes.length} meshes, ${tris} tris (${Date.now() - t0} ms)`);
}
