import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import { hashPassword, verifyPassword } from './cryptoUtil.js';

const DATA_DIR = path.resolve(process.cwd(), 'data');
const ADMINS_FILE = path.join(DATA_DIR, 'admins.json');

export class AdminStore {
  constructor() {
    this.admins = new Map(); // id -> admin
    this.load();
  }

  load() {
    try {
      if (!fs.existsSync(DATA_DIR)) {
        fs.mkdirSync(DATA_DIR, { recursive: true });
      }
      if (fs.existsSync(ADMINS_FILE)) {
        const raw = fs.readFileSync(ADMINS_FILE, 'utf8');
        const parsed = JSON.parse(raw);
        if (Array.isArray(parsed)) {
          for (const adm of parsed) {
            if (adm && adm.id && adm.login && adm.passwordHash) {
              this.admins.set(adm.id, adm);
            }
          }
        }
      }
      if (this.admins.size === 0) {
        const defaultLogin = (process.env.ADMIN_LOGIN || 'admin').trim();
        const defaultPass = process.env.ADMIN_PASS || 'admin123';
        const created = this.create({ login: defaultLogin, password: defaultPass });
        console.log(`[admin] Utworzono domyślne konto administratora: login="${created.login}", hasło="${defaultPass}" (zmień hasło lub dodaj własne konto w panelu)`);
      }
    } catch (err) {
      console.error('[admins] Failed to load admins:', err);
    }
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

  create({ login, password }) {
    const cleanLogin = String(login ?? '').trim();
    const rawPassword = String(password ?? '');

    if (!cleanLogin || cleanLogin.length < 2 || cleanLogin.length > 64) {
      throw new Error('Login administratora musi mieć od 2 do 64 znaków.');
    }
    if (!rawPassword || rawPassword.length < 6) {
      throw new Error('Hasło administratora musi mieć co najmniej 6 znaków.');
    }
    for (const adm of this.admins.values()) {
      if (adm.login.toLowerCase() === cleanLogin.toLowerCase()) {
        throw new Error('Administrator o takim loginie już istnieje.');
      }
    }

    const admin = {
      id: crypto.randomUUID(),
      login: cleanLogin,
      passwordHash: hashPassword(rawPassword),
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

  verify(login, password) {
    const needle = String(login ?? '').trim().toLowerCase();
    for (const adm of this.admins.values()) {
      if (adm.login.toLowerCase() === needle) {
        if (verifyPassword(String(password ?? ''), adm.passwordHash)) {
          return { id: adm.id, login: adm.login };
        }
        return null;
      }
    }
    return null;
  }
}
