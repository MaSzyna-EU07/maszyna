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
const ACCOUNTS_FILE = path.join(DATA_DIR, 'accounts.json');

export class AccountStore {
  constructor() {
    this.accounts = new Map();
    this.load();
  }

  load() {
    if (!fs.existsSync(DATA_DIR)) {
      fs.mkdirSync(DATA_DIR, { recursive: true });
    }
    if (!fs.existsSync(ACCOUNTS_FILE)) {
      this.save();
      return;
    }
    const raw = fs.readFileSync(ACCOUNTS_FILE, 'utf8');
    let parsed;
    try {
      parsed = JSON.parse(raw);
    } catch (err) {
      throw new Error(`[accounts] Damaged accounts.json (${err.message}). Refusing to overwrite.`);
    }
    if (!Array.isArray(parsed)) {
      throw new Error('[accounts] Invalid accounts.json format (expected array). Refusing to overwrite.');
    }
    for (const acc of parsed) {
      if (acc && acc.id && acc.login && acc.passwordHash) {
        this.accounts.set(acc.id, {
          ...acc,
          muted: Boolean(acc.muted),
          role: acc.role === 'dispatcher' ? 'dispatcher' : 'driver',
        });
      }
    }
  }

  save() {
    if (!fs.existsSync(DATA_DIR)) {
      fs.mkdirSync(DATA_DIR, { recursive: true });
    }
    const list = Array.from(this.accounts.values());
    const tmpFile = `${ACCOUNTS_FILE}.tmp`;
    fs.writeFileSync(tmpFile, JSON.stringify(list, null, 2), 'utf8');
    fs.renameSync(tmpFile, ACCOUNTS_FILE);
  }

  list() {
    return Array.from(this.accounts.values()).map((acc) => ({
      id: acc.id,
      email: acc.email,
      login: acc.login,
      muted: Boolean(acc.muted),
      role: acc.role === 'dispatcher' ? 'dispatcher' : 'driver',
      createdAt: acc.createdAt,
    }));
  }

  findById(id) {
    return this.accounts.get(id) ?? null;
  }

  findByLogin(login) {
    const needle = String(login).trim().toLowerCase();
    for (const acc of this.accounts.values()) {
      if (acc.login.toLowerCase() === needle) {
        return acc;
      }
    }
    return null;
  }

  async create({ email, login, password, role }) {
    const cleanEmail = String(email ?? '').trim().toLowerCase();
    const cleanLogin = String(login ?? '').trim();
    const rawPassword = String(password ?? '');
    const cleanRole = role === 'dispatcher' ? 'dispatcher' : 'driver';

    if (!cleanEmail || !/^[^\s@]+@[^\s@]+\.[^\s@]+$/.test(cleanEmail)) {
      throw new Error('Nieprawidłowy adres e-mail.');
    }
    if (!cleanLogin || cleanLogin.length < 2 || cleanLogin.length > 64) {
      throw new Error('Login musi mieć od 2 do 64 znaków.');
    }
    if (!rawPassword || rawPassword.length < 4) {
      throw new Error('Hasło musi mieć co najmniej 4 znaki.');
    }

    for (const acc of this.accounts.values()) {
      if (acc.login.toLowerCase() === cleanLogin.toLowerCase()) {
        throw new Error('Konto o takim loginie już istnieje.');
      }
      if (acc.email === cleanEmail) {
        throw new Error('Konto o takim adresie e-mail już istnieje.');
      }
    }

    const account = {
      id: crypto.randomUUID(),
      email: cleanEmail,
      login: cleanLogin,
      passwordHash: await hashPassword(rawPassword),
      muted: false,
      role: cleanRole,
      createdAt: new Date().toISOString(),
    };
    this.accounts.set(account.id, account);
    this.save();
    return {
      id: account.id,
      email: account.email,
      login: account.login,
      muted: account.muted,
      role: account.role,
      createdAt: account.createdAt,
    };
  }

  async update(id, { email, login, password, muted, role }) {
    const acc = this.accounts.get(id);
    if (!acc) return null;

    if (email !== undefined) {
      const cleanEmail = String(email).trim().toLowerCase();
      if (!cleanEmail || !/^[^\s@]+@[^\s@]+\.[^\s@]+$/.test(cleanEmail)) {
        throw new Error('Nieprawidłowy adres e-mail.');
      }
      for (const other of this.accounts.values()) {
        if (other.id !== id && other.email === cleanEmail) {
          throw new Error('Konto o takim adresie e-mail już istnieje.');
        }
      }
      acc.email = cleanEmail;
    }

    if (login !== undefined) {
      const cleanLogin = String(login).trim();
      if (!cleanLogin || cleanLogin.length < 2 || cleanLogin.length > 64) {
        throw new Error('Login musi mieć od 2 do 64 znaków.');
      }
      for (const other of this.accounts.values()) {
        if (other.id !== id && other.login.toLowerCase() === cleanLogin.toLowerCase()) {
          throw new Error('Konto o takim loginie już istnieje.');
        }
      }
      acc.login = cleanLogin;
    }

    if (password !== undefined && String(password).length > 0) {
      const rawPassword = String(password);
      if (rawPassword.length < 4) {
        throw new Error('Hasło musi mieć co najmniej 4 znaki.');
      }
      acc.passwordHash = await hashPassword(rawPassword);
    }

    if (muted !== undefined) {
      acc.muted = Boolean(muted);
    }

    if (role !== undefined) {
      acc.role = role === 'dispatcher' ? 'dispatcher' : 'driver';
    }

    this.save();
    return {
      id: acc.id,
      email: acc.email,
      login: acc.login,
      muted: Boolean(acc.muted),
      role: acc.role === 'dispatcher' ? 'dispatcher' : 'driver',
      createdAt: acc.createdAt,
    };
  }

  delete(id) {
    const acc = this.accounts.get(id);
    if (!acc) return null;
    this.accounts.delete(id);
    this.save();
    return acc;
  }

  async verify(login, password) {
    const acc = this.findByLogin(login);
    if (!acc) {
      await verifyAgainstDummy(String(password ?? ''));
      return null;
    }
    const ok = await verifyPassword(String(password ?? ''), acc.passwordHash);
    if (!ok) {
      return null;
    }
    return {
      id: acc.id,
      email: acc.email,
      login: acc.login,
      muted: Boolean(acc.muted),
      role: acc.role === 'dispatcher' ? 'dispatcher' : 'driver',
    };
  }
}
