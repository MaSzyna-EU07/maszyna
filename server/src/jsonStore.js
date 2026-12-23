/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const SERVER_ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
export const DATA_DIR = path.join(SERVER_ROOT, 'data');

// The list in the file, null when there is no file yet. Throws on a damaged one, so that it isn't written over.
export function loadJsonList(file) {
  if (!fs.existsSync(file)) return null;
  const name = path.basename(file);
  let parsed;
  try {
    parsed = JSON.parse(fs.readFileSync(file, 'utf8'));
  } catch (err) {
    throw new Error(`[data] Damaged ${name} (${err.message}). Refusing to overwrite.`);
  }
  if (!Array.isArray(parsed)) {
    throw new TypeError(`[data] Invalid ${name} format (expected array). Refusing to overwrite.`);
  }
  // a file from before, or copied in, may be readable by others (nothing to do on Windows: the folder's rights count there)
  fs.chmodSync(file, 0o600);
  return parsed;
}

// Written whole beside the old file and then put in its place, so that a crash leaves one or the other. Only the user of the
// server can read it: it holds password hashes.
export function saveJsonList(file, list) {
  fs.mkdirSync(path.dirname(file), { recursive: true, mode: 0o700 });
  const tmpFile = `${file}.tmp`;
  fs.rmSync(tmpFile, { force: true });
  const fd = fs.openSync(tmpFile, 'wx', 0o600);
  try {
    fs.writeFileSync(fd, JSON.stringify(list, null, 2), 'utf8');
    fs.fsyncSync(fd);
  } finally {
    fs.closeSync(fd);
  }
  fs.renameSync(tmpFile, file);
}
