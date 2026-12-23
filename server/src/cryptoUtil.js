/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import crypto from 'node:crypto';
import { promisify } from 'node:util';
import { MAX_CONCURRENT_HASHES, MAX_WAITING_HASHES } from './limits.js';

const scrypt = promisify(crypto.scrypt);

export class HashingBusyError extends Error {
  constructor() {
    super('Too many passwords are being checked');
  }
}

let hashing = 0;
const waiting = [];

// scrypt is slow and takes memory on purpose, so only a few run at once and only so many wait; the rest are refused.
async function scryptAsync(password, salt, length) {
  if (hashing >= MAX_CONCURRENT_HASHES) {
    if (waiting.length >= MAX_WAITING_HASHES) throw new HashingBusyError();
    await new Promise((resolve) => {
      waiting.push(resolve); // the one that ends hands its place over
    });
  } else {
    hashing++;
  }
  try {
    return await scrypt(password, salt, length);
  } finally {
    const next = waiting.shift();
    if (next) next();
    else hashing--;
  }
}

export async function hashPassword(password) {
  const salt = crypto.randomBytes(16).toString('hex');
  const derived = await scryptAsync(String(password), salt, 64);
  return `${salt}:${derived.toString('hex')}`;
}

export async function verifyPassword(password, storedHash) {
  const parts = String(storedHash ?? '').split(':');
  if (parts.length !== 2) return false;
  const [salt, keyHex] = parts;
  if (!salt || !keyHex || keyHex.length % 2 !== 0) return false;
  const keyBuf = Buffer.from(keyHex, 'hex');
  const derived = await scryptAsync(String(password ?? ''), salt, 64);
  if (keyBuf.length !== derived.length) return false;
  return crypto.timingSafeEqual(keyBuf, derived);
}

// a hash of no password
const dummyHash = `${crypto.randomBytes(16).toString('hex')}:${crypto.randomBytes(64).toString('hex')}`;

// Takes as long as verifyPassword() against a stored hash, and fails: for a login that doesn't exist, so that the
// time of the answer doesn't tell whether it does.
export async function verifyAgainstDummy(password) {
  await verifyPassword(password, dummyHash);
  return false;
}
