/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

const MAX_KEYS = 20000;
const MAX_KNOWN_ADDRESSES = 8;

// The clock of the limits: unlike Date.now() it doesn't jump when the time of the machine is set.
export function monotonicNow() {
  return performance.now();
}

// At most `limit` in each window of time.
export class FixedWindow {
  used = 0;

  constructor({ limit, windowMs }) {
    this.limit = limit;
    this.windowMs = windowMs;
    this.startedAt = monotonicNow();
  }

  take(cost = 1, now = monotonicNow()) {
    if (now - this.startedAt >= this.windowMs) {
      this.startedAt = now;
      this.used = 0;
    }
    if (this.used + cost > this.limit) return false;
    this.used += cost;
    return true;
  }

  isFull(now = monotonicNow()) {
    return this.used >= this.limit && now - this.startedAt < this.windowMs;
  }

  msLeft(now = monotonicNow()) {
    return Math.max(0, this.startedAt + this.windowMs - now);
  }
}

// So many at once, then so many a second. Unlike a window it never makes anybody wait longer than one takes to come back.
export class TokenBucket {
  constructor({ burst, perSecond }) {
    this.burst = burst;
    this.perSecond = perSecond;
    this.left = burst;
    this.at = monotonicNow();
  }

  msUntil(cost = 1, now = monotonicNow()) {
    this.left = Math.min(this.burst, this.left + ((now - this.at) / 1000) * this.perSecond);
    this.at = now;
    return this.left >= cost ? 0 : Math.ceil(((cost - this.left) / this.perSecond) * 1000);
  }

  take(cost = 1, now = monotonicNow()) {
    if (this.msUntil(cost, now) > 0) return false;
    this.left -= cost;
    return true;
  }
}

// A window for each key. The number of keys is bounded: the oldest go first.
export class RateLimiter {
  windows = new Map();

  constructor(rule) {
    this.rule = rule;
  }

  take(key, cost = 1) {
    let window = this.windows.get(key);
    if (!window || window.msLeft() === 0) {
      this.windows.delete(key);
      window = new FixedWindow(this.rule);
      this.windows.set(key, window);
      this.prune();
    }
    return window.take(cost);
  }

  isFull(key) {
    return this.windows.get(key)?.isFull() ?? false;
  }

  giveBack(key) {
    const window = this.windows.get(key);
    if (window && window.used > 0) window.used--;
  }

  clear(key) {
    this.windows.delete(key);
  }

  // The windows are in the order they began, so those that ended are at the front.
  prune() {
    for (const [key, window] of this.windows) {
      if (window.msLeft() > 0 && this.windows.size <= MAX_KEYS) return;
      this.windows.delete(key);
    }
  }
}

// Guessing of passwords. An attempt counts as failed from its start, so that many at once don't slip through.
// Failures lock the account for the address they came from. Many of them from everywhere lock it for the addresses it hasn't
// logged in from, so that guessing from many addresses ends, while the owner still gets in from the usual one.
export class LoginGuard {
  knownAddresses = new Map();

  constructor(limits) {
    this.byAddress = new RateLimiter(limits.attemptsPerAddress);
    this.byPair = new RateLimiter(limits.failsPerAccountAndAddress);
    this.byAccount = new RateLimiter(limits.failsPerAccount);
  }

  // null when the attempt may go on, else what is locked: 'address' or 'account'
  begin(login, address) {
    if (!this.byAddress.take(address)) return 'address';
    const account = String(login).trim().toLowerCase();
    const pair = `${account}\n${address}`;
    const known = this.knownAddresses.get(account)?.has(address) ?? false;
    if (this.byPair.isFull(pair) || (!known && this.byAccount.isFull(account))) return 'account';
    this.byPair.take(pair);
    this.byAccount.take(account);
    return null;
  }

  // the password wasn't checked after all
  cancelled(login, address) {
    const account = String(login).trim().toLowerCase();
    this.byAddress.giveBack(address);
    this.byPair.giveBack(`${account}\n${address}`);
    this.byAccount.giveBack(account);
  }

  succeeded(login, address) {
    const account = String(login).trim().toLowerCase();
    this.byAddress.giveBack(address);
    this.byPair.clear(`${account}\n${address}`);
    this.byAccount.giveBack(account);
    // only accounts that exist get here, so the map is as long as the list of the accounts at most
    const known = this.knownAddresses.get(account) ?? new Set();
    known.delete(address);
    known.add(address);
    if (known.size > MAX_KNOWN_ADDRESSES) known.delete(known.values().next().value);
    this.knownAddresses.set(account, known);
  }
}
