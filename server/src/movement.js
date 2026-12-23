/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import { MAX_SPEED_KMH, MOVEMENT } from './limits.js';
import { FixedWindow, monotonicNow } from './rateLimiter.js';

function distance(a, b) {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

// The vehicles of a train are coupled: the centres of two next to each other can't be further apart than their lengths allow.
function isOneTrain(vehicles, lengths) {
  const halfLength = (vehicle) => (lengths.get(vehicle.name) || MOVEMENT.unknownLength) / 2;
  return vehicles.every((vehicle, i) => {
    if (i === 0) return true;
    const previous = vehicles[i - 1];
    return distance(vehicle.pos, previous.pos) <= halfLength(vehicle) + halfLength(previous) + MOVEMENT.couplerGap;
  });
}

// Whether the states of one player's train could be true: it is one train, and it moves no faster than it says.
// The server doesn't know the tracks, so a train that drives off them at a likely speed passes.
export class MovementGuard {
  lengths = new Map(); // of the vehicles the server gave to the player, by name
  places = new Map(); // where they were last: name -> positions, as names may repeat
  speed = 0; // m/s
  reach = MOVEMENT.slack; // how far the train may have gone since
  checkedAt = 0;
  refusedSince = null;
  jumps = new FixedWindow(MOVEMENT.jumps);

  // A vehicle new in the consist may be anywhere (the player took another train); one that stays has to go on from its place.
  setConsist(vehicles) {
    this.lengths = new Map(vehicles.map(({ name, length }) => [name, length]));
    for (const name of this.places.keys()) {
      if (!this.lengths.has(name)) this.places.delete(name);
    }
  }

  // The states of the vehicles the player holds, without the others.
  ownVehicles(vehicles) {
    return vehicles.filter(({ name }) => this.lengths.has(name));
  }

  // 'ok', 'refused' (don't use the state) or 'banned' (too many jumps: disconnect the player)
  check(vehicles, now = monotonicNow()) {
    const own = this.ownVehicles(vehicles);
    const speed = Math.max(0, ...own.map((vehicle) => Math.abs(vehicle.vel))) / 3.6;
    this.extendReach(Math.max(speed, this.speed), now);

    const oneTrain = isOneTrain(vehicles, this.lengths);
    const moved = this.furthestMove(own);
    if (oneTrain && moved <= this.reach) {
      this.accept(own, speed, this.reach - moved);
      return 'ok';
    }
    if (this.refusedSince === null) {
      this.refusedSince = now;
      return this.jumps.take(1, now) ? 'refused' : 'banned';
    }
    if (now - this.refusedSince < MOVEMENT.holdMs) return 'refused';
    this.refusedSince = null;
    if (!oneTrain) return 'refused';
    this.accept(own, speed, MOVEMENT.slack);
    return 'ok';
  }

  // What a silence of the network held back comes at once, beginning with the speed from before it: the train may have sped up
  // since. For the time between two states of a working network that adds nothing.
  extendReach(speed, now) {
    const furthest = MovementGuard.wayIn(MOVEMENT.lagMs / 1000, speed);
    const elapsed = Math.min(now - this.checkedAt, MOVEMENT.lagMs) / 1000;
    this.reach = Math.min(MOVEMENT.slack + furthest, this.reach + MovementGuard.wayIn(elapsed, speed));
    this.checkedAt = now;
  }

  static wayIn(seconds, speed) {
    const fastest = MAX_SPEED_KMH / 3.6;
    const steady = Math.min(speed * MOVEMENT.speedFactor + MOVEMENT.extraSpeed, fastest);
    return Math.min(steady * seconds + (MOVEMENT.acceleration * seconds ** 2) / 2, fastest * seconds);
  }

  furthestMove(vehicles) {
    let furthest = 0;
    for (const { name, pos } of vehicles) {
      const before = this.places.get(name);
      if (before) furthest = Math.max(furthest, Math.min(...before.map((place) => distance(pos, place))));
    }
    return furthest;
  }

  accept(vehicles, speed, reach) {
    for (const { name } of vehicles) this.places.set(name, []);
    for (const { name, pos } of vehicles) this.places.get(name).push(pos);
    this.speed = speed;
    this.reach = reach;
    this.refusedSince = null;
  }
}
