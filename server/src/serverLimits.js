/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import {
  ALL_BYTES,
  ALL_MESSAGES,
  CONSISTS,
  LOGIN_LIMITS,
  MAX_UNAUTH_CONNECTIONS,
  MAX_UNAUTH_CONNECTIONS_PER_ADDRESS,
  MOVEMENT,
  NEW_VEHICLES,
  TYPE_RATE_LIMITS,
} from './limits.js';
import { LoginGuard, monotonicNow, RateLimiter, TokenBucket } from './rateLimiter.js';

const MAX_KINDS_REMEMBERED = 4096;

// The messages of one connection: all of them, and those of each type with a budget.
export class MessageBudget {
  messages = new TokenBucket(ALL_MESSAGES);
  bytes = new TokenBucket(ALL_BYTES);
  byType = new Map([...TYPE_RATE_LIMITS].map(([type, rule]) => [type, new TokenBucket(rule)]));
  consists = new TokenBucket(CONSISTS);
  answers = new RateLimiter({ limit: 1, windowMs: 1000 });

  countMessage(bytes) {
    return this.messages.take() && this.bytes.take(bytes);
  }

  take(type) {
    if (type === 'consist') {
      return this.msUntilNextConsist() === 0 && this.byType.get(type).take() && this.consists.take();
    }
    return this.byType.get(type)?.take() ?? true;
  }

  // true the first time in a second that a type is refused: the sender is told once, not for every message
  firstRefusal(type) {
    return this.answers.take(type);
  }

  msUntilNextConsist() {
    return Math.max(this.byType.get('consist').msUntil(), this.consists.msUntil());
  }
}

// The other players' games load every vehicle of a kind they haven't got yet and keep it until the scenario ends. An account
// may show only so many new ones in a time; those it showed before cost nothing.
class VehicleLoads {
  byAccount = new Map();

  // 0 when the consist may be shown now, else in how many ms
  take(accountId, vehicles) {
    const account = this.byAccount.get(accountId) ?? { shown: new Map(), budget: new TokenBucket(NEW_VEHICLES) };
    this.byAccount.set(accountId, account);

    const counts = new Map();
    for (const { basedir, typename, skin, reversed } of vehicles) {
      const kind = JSON.stringify([basedir, typename, skin, reversed]);
      counts.set(kind, (counts.get(kind) ?? 0) + 1);
    }
    let added = 0;
    for (const [kind, count] of counts) {
      added += Math.max(0, count - (account.shown.get(kind) ?? 0));
    }
    if (!account.budget.take(added)) return account.budget.msUntil(added);

    if (account.shown.size > MAX_KINDS_REMEMBERED) account.shown.clear();
    for (const [kind, count] of counts) {
      account.shown.set(kind, Math.max(count, account.shown.get(kind) ?? 0));
    }
    return 0;
  }
}

// What the connections of one server share.
export class ServerLimits {
  logins = new LoginGuard(LOGIN_LIMITS);
  vehicleLoads = new VehicleLoads();
  blockedUntil = new Map();
  unauthTotal = 0;
  unauthByAddress = new Map();

  tryAddUnauthenticated(address) {
    const forAddress = this.unauthByAddress.get(address) ?? 0;
    if (this.unauthTotal >= MAX_UNAUTH_CONNECTIONS || forAddress >= MAX_UNAUTH_CONNECTIONS_PER_ADDRESS) return false;
    this.unauthTotal++;
    this.unauthByAddress.set(address, forAddress + 1);
    return true;
  }

  removeUnauthenticated(address) {
    this.unauthTotal = Math.max(0, this.unauthTotal - 1);
    const forAddress = (this.unauthByAddress.get(address) ?? 1) - 1;
    if (forAddress > 0) {
      this.unauthByAddress.set(address, forAddress);
    } else {
      this.unauthByAddress.delete(address);
    }
  }

  blockAccount(accountId) {
    this.blockedUntil.set(accountId, monotonicNow() + MOVEMENT.blockMs);
  }

  isBlocked(accountId) {
    if ((this.blockedUntil.get(accountId) ?? 0) > monotonicNow()) return true;
    this.blockedUntil.delete(accountId);
    return false;
  }
}
