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
import crypto from 'node:crypto';
import { fileURLToPath } from 'node:url';
import { hashPassword, verifyAgainstDummy, verifyPassword } from './cryptoUtil.js';

const SERVER_ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const DATA_DIR = path.join(SERVER_ROOT, 'data');
const ADMINS_FILE = path.join(DATA_DIR, 'admins.json');

export class AdminStore {
  constructor() {
    this.admins = new Map();
    this.loadSync();
  }

  loadSync() {
    if (!fs.existsSync(DATA_DIR)) {
      fs.mkdirSync(DATA_DIR, { recursive: true });
    }
    if (fs.existsSync(ADMINS_FILE)) {
      const raw = fs.readFileSync(ADMINS_FILE, 'utf8');
      let parsed;
      try {
        parsed = JSON.parse(raw);
      } catch (err) {
        throw new Error(`[admins] Damaged admins.json (${err.message}). Refusing to start.`);
      }
      if (!Array.isArray(parsed)) {
        throw new Error('[admins] Invalid admins.json format (expected array).');
      }
      for (const adm of parsed) {
        if (adm && adm.id && adm.login && adm.passwordHash) {
          this.admins.set(adm.id, adm);
        }
      }
    }
  }

  async ensureInitialAdmin() {
    if (this.admins.size > 0) return;
    const defaultLogin = (process.env.ADMIN_LOGIN || 'admin').trim();
    const envPass = process.env.ADMIN_PASS || '';
    if (!envPass || envPass.length < 8) {
      throw new Error(
        '[admins] No admin accounts exist. Set ADMIN_PASS (min 8 chars) in environment before starting.'
      );
    }
    await this.create({ login: defaultLogin, password: envPass });
    console.log(`[admin] Initialized admin account "${defaultLogin}" from ADMIN_PASS.`);
  }

  save() {
    if (!fs.existsSync(DATA_DIR)) {
      fs.mkdirSync(DATA_DIR, { recursive: true });
    }
    const list = Array.from(this.admins.values());
    const tmpFile = `${ADMINS_FILE}.tmp`;
    fs.writeFileSync(tmpFile, JSON.stringify(list, null, 2), 'utf8');
    fs.renameSync(tmpFile, ADMINS_FILE);
  }

  list() {
    return Array.from(this.admins.values()).map((adm) => ({
      id: adm.id,
      login: adm.login,
      createdAt: adm.createdAt,
    }));
  }

  async create({ login, password }) {
    const cleanLogin = String(login ?? '').trim();
    const rawPassword = String(password ?? '');

    if (!cleanLogin || cleanLogin.length < 2 || cleanLogin.length > 64) {
      throw new Error('Login administratora musi mieć od 2 do 64 znaków.');
    }
    if (!rawPassword || rawPassword.length < 8) {
      throw new Error('Hasło administratora musi mieć co najmniej 8 znaków.');
    }
    for (const adm of this.admins.values()) {
      if (adm.login.toLowerCase() === cleanLogin.toLowerCase()) {
        throw new Error('Administrator o takim loginie już istnieje.');
      }
    }

    const admin = {
      id: crypto.randomUUID(),
      login: cleanLogin,
      passwordHash: await hashPassword(rawPassword),
      createdAt: new Date().toISOString(),
    };
    this.admins.set(admin.id, admin);
    this.save();
    return {
      id: admin.id,
      login: admin.login,
      createdAt: admin.createdAt,
    };
  }

  async updatePassword(id, currentPassword, newPassword) {
    const adm = this.admins.get(id);
    if (!adm) throw new Error('Nie znaleziono konta administratora.');
    const ok = await verifyPassword(String(currentPassword ?? ''), adm.passwordHash);
    if (!ok) throw new Error('Obecne hasło jest nieprawidłowe.');
    const rawNew = String(newPassword ?? '');
    if (rawNew.length < 8) {
      throw new Error('Nowe hasło musi mieć co najmniej 8 znaków.');
    }
    adm.passwordHash = await hashPassword(rawNew);
    this.save();
  }

  delete(id) {
    if (this.admins.size <= 1) {
      throw new Error('Nie można usunąć ostatniego konta administratora.');
    }
    const adm = this.admins.get(id);
    if (!adm) return null;
    this.admins.delete(id);
    this.save();
    return adm;
  }

  async verify(login, password) {
    const needle = String(login ?? '').trim().toLowerCase();
    for (const adm of this.admins.values()) {
      if (adm.login.toLowerCase() === needle) {
        if (await verifyPassword(String(password ?? ''), adm.passwordHash)) {
          return { id: adm.id, login: adm.login };
        }
        return null;
      }
    }
    await verifyAgainstDummy(String(password ?? ''));
    return null;
  }
}
