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
import { checkPassword, checkPlayerLogin, loginSkeleton, UserError } from './credentials.js';
import { hashPassword, verifyAgainstDummy, verifyPassword } from './cryptoUtil.js';
import { DATA_DIR, loadJsonList, saveJsonList } from './jsonStore.js';
import { MIN_PLAYER_PASSWORD } from './limits.js';

function checkEmail(email) {
  const clean = String(email ?? '').trim().toLowerCase();
  if (clean.length > 254 || !/^[^\s@]+@[^\s@.]+(?:\.[^\s@.]+)+$/.test(clean)) {
    throw new UserError('Nieprawidłowy adres e-mail.');
  }
  return clean;
}

function publicFields(acc) {
  return {
    id: acc.id,
    email: acc.email,
    login: acc.login,
    muted: Boolean(acc.muted),
    role: acc.role === 'dispatcher' ? 'dispatcher' : 'driver',
    createdAt: acc.createdAt,
  };
}

export class AccountStore {
  constructor(dataDir = DATA_DIR) {
    this.file = path.join(dataDir, 'accounts.json');
    this.accounts = new Map();
    this.load();
  }

  load() {
    const stored = loadJsonList(this.file);
    if (!stored) {
      this.save();
      return;
    }
    for (const acc of stored) {
      if (acc?.id && acc.login && acc.passwordHash) {
        this.accounts.set(acc.id, {
          ...acc,
          muted: Boolean(acc.muted),
          role: acc.role === 'dispatcher' ? 'dispatcher' : 'driver',
        });
      }
    }
  }

  save() {
    saveJsonList(this.file, [...this.accounts.values()]);
  }

  list() {
    return [...this.accounts.values()].map(publicFields);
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

  // Throws when another account has the e-mail or the login, or a login that looks like it.
  checkUnique(id, { email, login }) {
    for (const other of this.accounts.values()) {
      if (other.id === id) continue;
      if (login !== undefined && loginSkeleton(other.login) === loginSkeleton(login)) {
        throw new UserError('Konto o takim lub łudząco podobnym loginie już istnieje.');
      }
      if (email !== undefined && other.email === email) {
        throw new UserError('Konto o takim adresie e-mail już istnieje.');
      }
    }
  }

  async create({ email, login, password, role }) {
    const cleanEmail = checkEmail(email);
    const cleanLogin = checkPlayerLogin(login);
    const passwordHash = await hashPassword(checkPassword(password, cleanLogin, MIN_PLAYER_PASSWORD));
    // after the wait, as another account may have been made during it
    this.checkUnique(null, { email: cleanEmail, login: cleanLogin });

    const account = {
      id: crypto.randomUUID(),
      email: cleanEmail,
      login: cleanLogin,
      passwordHash,
      muted: false,
      role: role === 'dispatcher' ? 'dispatcher' : 'driver',
      createdAt: new Date().toISOString(),
    };
    this.accounts.set(account.id, account);
    this.save();
    return publicFields(account);
  }

  // Changes all the given fields, or none when one of them is wrong.
  async update(id, { email, login, password, muted, role }) {
    const acc = this.accounts.get(id);
    if (!acc) return null;

    const changes = {};
    if (email !== undefined) changes.email = checkEmail(email);
    // an unchanged login from before the rules of the names stays valid
    if (login !== undefined && String(login).trim() !== acc.login) changes.login = checkPlayerLogin(login);
    if (muted !== undefined) changes.muted = Boolean(muted);
    if (role !== undefined) changes.role = role === 'dispatcher' ? 'dispatcher' : 'driver';
    if (password !== undefined && String(password).length > 0) {
      changes.passwordHash = await hashPassword(checkPassword(password, changes.login ?? acc.login, MIN_PLAYER_PASSWORD));
    }
    this.checkUnique(id, changes);
    if (!this.accounts.has(id)) return null; // deleted during the wait

    Object.assign(acc, changes);
    this.save();
    return publicFields(acc);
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
    const { passwordHash } = acc;
    const ok = await verifyPassword(String(password ?? ''), passwordHash);
    // deleted, or given another password, while this one was being checked
    if (!ok || this.accounts.get(acc.id)?.passwordHash !== passwordHash) return null;
    return publicFields(acc);
  }
}
