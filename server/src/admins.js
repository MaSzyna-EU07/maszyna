/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import path from 'node:path';
import crypto from 'node:crypto';
import { checkLogin, checkPassword, UserError } from './credentials.js';
import { hashPassword, verifyAgainstDummy, verifyPassword } from './cryptoUtil.js';
import { DATA_DIR, loadJsonList, saveJsonList } from './jsonStore.js';
import { MIN_ADMIN_PASSWORD } from './limits.js';

export class AdminStore {
  constructor(dataDir = DATA_DIR) {
    this.file = path.join(dataDir, 'admins.json');
    this.admins = new Map();
    for (const adm of loadJsonList(this.file) ?? []) {
      if (adm?.id && adm.login && adm.passwordHash) {
        this.admins.set(adm.id, adm);
      }
    }
  }

  async ensureInitialAdmin(env = process.env) {
    if (this.admins.size > 0) return;
    if (!env.ADMIN_PASS) {
      throw new Error(
        `[admins] No admin accounts exist. Set ADMIN_PASS (min ${MIN_ADMIN_PASSWORD} chars) in environment before starting.`
      );
    }
    const { login } = await this.create({ login: env.ADMIN_LOGIN || 'admin', password: env.ADMIN_PASS });
    console.log(`[admin] Initialized admin account "${login}" from ADMIN_PASS.`);
  }

  save() {
    saveJsonList(this.file, [...this.admins.values()]);
  }

  list() {
    return Array.from(this.admins.values()).map((adm) => ({
      id: adm.id,
      login: adm.login,
      createdAt: adm.createdAt,
    }));
  }

  async create({ login, password }) {
    const cleanLogin = checkLogin(login);
    const passwordHash = await hashPassword(checkPassword(password, cleanLogin, MIN_ADMIN_PASSWORD));
    for (const adm of this.admins.values()) {
      if (adm.login.toLowerCase() === cleanLogin.toLowerCase()) {
        throw new UserError('Administrator o takim loginie już istnieje.');
      }
    }

    const admin = {
      id: crypto.randomUUID(),
      login: cleanLogin,
      passwordHash,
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
    if (!adm) throw new UserError('Nie znaleziono konta administratora.');
    const ok = await verifyPassword(String(currentPassword ?? ''), adm.passwordHash);
    if (!ok) throw new UserError('Obecne hasło jest nieprawidłowe.');
    adm.passwordHash = await hashPassword(checkPassword(newPassword, adm.login, MIN_ADMIN_PASSWORD));
    this.save();
  }

  delete(id) {
    if (this.admins.size <= 1) {
      throw new UserError('Nie można usunąć ostatniego konta administratora.');
    }
    const adm = this.admins.get(id);
    if (!adm) return null;
    this.admins.delete(id);
    this.save();
    return adm;
  }

  async verify(login, password) {
    const needle = String(login ?? '').trim().toLowerCase();
    const adm = [...this.admins.values()].find((candidate) => candidate.login.toLowerCase() === needle);
    if (!adm) {
      await verifyAgainstDummy(String(password ?? ''));
      return null;
    }
    const { passwordHash } = adm;
    const ok = await verifyPassword(String(password ?? ''), passwordHash);
    // deleted, or given another password, while this one was being checked
    if (!ok || this.admins.get(adm.id)?.passwordHash !== passwordHash) return null;
    return { id: adm.id, login: adm.login };
  }
}
