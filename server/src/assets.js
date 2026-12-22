import fs from 'node:fs';
import path from 'node:path';
import { isSafeRelativePath } from './protocol.js';

const SCENERY_DIR = path.resolve(process.cwd(), 'scenery');
const DYNAMIC_DIR = path.resolve(process.cwd(), 'dynamic');
const ALLOWED_EXTS = new Set([
  '.scn', '.scm', '.inc', '.ctr', '.txt', '.txtf', '.fiz', '.mmd',
  '.e3d', '.t3d', '.mat', '.dds', '.tga', '.png', '.bmp', '.jpg',
  '.jpeg', '.wav', '.ogg', '.flac', '.sbt', '.py',
]);

export function ensureAssetDirs() {
  fs.mkdirSync(SCENERY_DIR, { recursive: true });
  fs.mkdirSync(DYNAMIC_DIR, { recursive: true });
}

export function listAvailableAssets() {
  ensureAssetDirs();
  const sceneries = [];
  const dynamics = [];

  for (const entry of fs.readdirSync(SCENERY_DIR, { withFileTypes: true })) {
    if (entry.isFile() && entry.name.toLowerCase().endsWith('.scn')) {
      sceneries.push(entry.name);
    }
  }

  for (const dir of fs.readdirSync(DYNAMIC_DIR, { withFileTypes: true })) {
    if (!dir.isDirectory()) continue;
    const subPath = path.join(DYNAMIC_DIR, dir.name);
    const types = [];
    for (const f of fs.readdirSync(subPath, { withFileTypes: true })) {
      if (f.isFile() && f.name.toLowerCase().endsWith('.fiz')) {
        types.push(f.name.slice(0, -4));
      }
    }
    if (types.length > 0) {
      dynamics.push({ folder: dir.name, types: types.sort() });
    }
  }

  return {
    sceneries: sceneries.sort(),
    dynamics: dynamics.sort((a, b) => a.folder.localeCompare(b.folder)),
  };
}

export function readServerAsset(virtualPath) {
  if (!isSafeRelativePath(virtualPath)) return null;
  const norm = virtualPath.replace(/\\/g, '/');
  const ext = path.posix.extname(norm).toLowerCase();
  if (!ALLOWED_EXTS.has(ext)) return null;

  let baseDir = null;
  let rel = null;
  if (norm.toLowerCase().startsWith('scenery/')) {
    baseDir = SCENERY_DIR;
    rel = norm.slice('scenery/'.length);
  } else if (norm.toLowerCase().startsWith('dynamic/')) {
    baseDir = DYNAMIC_DIR;
    rel = norm.slice('dynamic/'.length);
  } else {
    return null;
  }

  let resolved = path.resolve(baseDir, rel);
  if (!resolved.startsWith(baseDir + path.sep)) return null;
  if (!fs.existsSync(resolved)) {
    // Case-insensitive fallback for Linux servers hosting Windows-cased sceneries/vehicles
    const parts = rel.split('/');
    let cur = baseDir;
    for (const seg of parts) {
      if (!fs.existsSync(cur) || !fs.statSync(cur).isDirectory()) {
        cur = null;
        break;
      }
      const entries = fs.readdirSync(cur);
      const match = entries.find((e) => e.toLowerCase() === seg.toLowerCase());
      if (!match) {
        cur = null;
        break;
      }
      cur = path.join(cur, match);
    }
    if (!cur || !cur.startsWith(baseDir + path.sep) || !fs.existsSync(cur)) return null;
    resolved = cur;
  }
  const stat = fs.statSync(resolved);
  if (!stat.isFile() || stat.size === 0 || stat.size > 16 * 1024 * 1024) return null;
  return fs.readFileSync(resolved);
}
