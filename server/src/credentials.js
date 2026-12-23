/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import { MAX_PASSWORD } from './limits.js';

// A mistake of the person at the panel, whose text may be shown to them. The text of any other error stays in the log.
export class UserError extends Error {
  constructor(message, status = 400) {
    super(message);
    this.status = status;
  }
}

// Latin letters only: letters of other alphabets that look the same would make two names look like one.
const LOGIN_FORMAT = /^[\p{Script=Latin}\d](?:[\p{Script=Latin}\d ._-]*[\p{Script=Latin}\d])?$/u;

// Names a player could pass for the server or the staff with ("SYSTEM" is how the game signs its own lines of the chat).
const RESERVED_LOGINS = new Set(
  ['system', 'server', 'serwer', 'admin', 'administrator', 'root', 'moderator', 'dispatcher', 'dyzurny', 'dyzurny ruchu'].map(
    loginSkeleton
  )
);

// The same for logins that look alike: without case, accents and separators, and with 1/l/i and 0/o as one.
export function loginSkeleton(login) {
  return String(login)
    .normalize('NFKD')
    .toLowerCase()
    .replaceAll('ł', 'l')
    .replace(/[^\p{L}\p{N}]/gu, '')
    .replace(/[1l]/g, 'i')
    .replaceAll('0', 'o');
}

export function checkLogin(login) {
  const clean = String(login ?? '').trim().normalize('NFC');
  if (clean.length < 2 || clean.length > 64) {
    throw new UserError('Login musi mieć od 2 do 64 znaków.');
  }
  if (!LOGIN_FORMAT.test(clean)) {
    throw new UserError('Login może mieć tylko litery łacińskie, cyfry, spacje i znaki . _ -');
  }
  return clean;
}

export function checkPlayerLogin(login) {
  const clean = checkLogin(login);
  if (RESERVED_LOGINS.has(loginSkeleton(clean))) {
    throw new UserError('Ten login jest zastrzeżony.');
  }
  return clean;
}

export function checkPassword(password, login, minLength) {
  const raw = String(password ?? '');
  if (raw.length < minLength || raw.length > MAX_PASSWORD) {
    throw new UserError(`Hasło musi mieć od ${minLength} do ${MAX_PASSWORD} znaków.`);
  }
  const holdsLogin = login.length >= 4 && raw.toLowerCase().includes(login.toLowerCase());
  if (new Set(raw).size < 5 || holdsLogin) {
    throw new UserError('Hasło jest zbyt proste (za mało różnych znaków albo zawiera login).');
  }
  return raw;
}
