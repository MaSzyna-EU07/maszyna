/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Sessions of honest players against the real code of the server, in a time of their own: minutes of play take a second or two,
// and always go the same way. What is made up here is the time, the line between a player and the server, and the game.

import { EventEmitter } from 'node:events';
import { HEARTBEAT_MS } from '../src/limits.js';
import { RoomManager } from '../src/rooms.js';
import { PlayerHost } from '../src/wsServer.js';

const { setImmediate: nextTurn } = globalThis;
export const PASSWORD = 'pass1234';
const RECONNECT_MS = 5000; // the game's
const STATE_MS = 50;

// Runs what was put off, in the order of its time; performance.now(), Date.now() and the timers of the server follow it.
class Clock {
  ms = 1000;
  wall = Date.UTC(2026, 11, 23);
  #waiting = [];
  #count = 0;

  constructor(t) {
    t.mock.method(performance, 'now', () => this.ms);
    t.mock.method(Date, 'now', () => this.wall + this.ms);
    t.mock.method(globalThis, 'setTimeout', (action, ms = 0) => this.at(this.ms + ms, action));
    t.mock.method(globalThis, 'clearTimeout', (timer) => {
      if (timer) timer.action = null;
    });
  }

  at(ms, action) {
    const timer = { ms, order: this.#count++, action, unref: () => timer };
    // most are put off by about the same, so the place is near the end
    let i = this.#waiting.length;
    while (i > 0 && this.#waiting[i - 1].ms > ms) i--;
    this.#waiting.splice(i, 0, timer);
    return timer;
  }

  async run(seconds) {
    const end = this.ms + seconds * 1000;
    while (this.#waiting.length > 0 && this.#waiting[0].ms <= end) {
      const { ms, action } = this.#waiting.shift();
      this.ms = Math.max(this.ms, ms);
      if (!action) continue;
      action();
      await new Promise(nextTurn); // what the action started goes on first
    }
    this.ms = end;
  }
}

// The server's end of a connection.
class Socket extends EventEmitter {
  readyState = 1;
  bufferedAmount = 0;

  constructor(line) {
    super();
    this.line = line;
  }

  send(raw) {
    this.line.down(() => this.line.onMessage(JSON.parse(String(raw))));
  }

  ping() {
    this.line.down(() => this.line.up(() => this.emit('pong')));
  }

  close(code) {
    if (this.readyState !== 1) return;
    this.readyState = 2;
    this.line.down(() => this.line.onClose(code));
    this.line.world.clock.at(this.line.world.clock.ms, () => this.end());
  }

  terminate() {
    this.close(1006);
  }

  end() {
    if (this.readyState === 3) return;
    this.readyState = 3;
    this.emit('close');
  }
}

// A TCP connection: nothing is lost or changes places, what is sent during a stall comes after it, all at once.
class Line {
  latencyMs = 40;
  jitterMs = 15;
  loss = 0; // the share of messages that have to be sent again, and hold up those behind them
  #silentUntil = 0;
  #upAt = 0;
  #downAt = 0;
  cut = false;

  constructor(world, handlers) {
    this.world = world;
    Object.assign(this, handlers);
    this.socket = new Socket(this);
  }

  stall(seconds) {
    this.#silentUntil = this.world.clock.ms + seconds * 1000;
  }

  #arrival(after) {
    const { clock, random } = this.world;
    const again = random() < this.loss ? 200 + random() * 1000 : 0;
    return Math.max(after, clock.ms + this.latencyMs + random() * this.jitterMs + again, this.#silentUntil + random());
  }

  up(action) {
    this.#upAt = this.#arrival(this.#upAt);
    this.world.clock.at(this.#upAt, () => {
      if (!this.cut && this.socket.readyState === 1) action();
    });
  }

  down(action) {
    this.#downAt = this.#arrival(this.#downAt);
    this.world.clock.at(this.#downAt, () => {
      if (!this.cut) action();
    });
  }
}

// The vehicles of a train and where it is on a line with curves.
export class Train {
  speed = 0; // m/s
  target = 0;
  metres = 0;

  constructor(name, count = 1, { length = 16, kind = 'wagon', metres = 0 } = {}) {
    this.metres = metres;
    this.vehicles = Array.from({ length: count }, (_, i) => ({
      name: `${name}-${i}`, basedir: 'pkp/a', typename: `${kind}${i % 6}`, skin: '', reversed: false, length,
    }));
  }

  move(seconds) {
    const change = this.target > this.speed ? 1.2 : -1.3; // m/s2
    const speed = this.speed + change * seconds;
    this.speed = change > 0 ? Math.min(this.target, speed) : Math.max(this.target, speed);
    this.metres += this.speed * seconds;
  }

  states() {
    let at = this.metres;
    return this.vehicles.map(({ name, length }) => {
      const angle = at / 800;
      at -= length + 1;
      const front = [-Math.sin(angle), 0, Math.cos(angle)];
      return {
        name, track: 'tor', pos: [800 * Math.cos(angle), 200, 800 * Math.sin(angle)], front, up: [0, 1, 0], left: [front[2], 0, -front[0]],
        vel: this.speed * 3.6, pant_front: true, pant_rear: false, lights_front: 1025, lights_rear: 0, door_left: 0, door_locked: true,
        axles: [{ track: 'tor', path: 0, dist: 12.345678, dir: 1 }, { track: '', path: -3, dist: 5.4321, dir: 1 }],
      };
    });
  }
}

// The game of a player: it logs in, reconnects by itself after 5 s and sends about 20 states a second, as mp_client.cpp does.
export class Player {
  train = null;
  frameMs = 16;
  received = [];
  closes = [];
  attempts = 0;
  settings = {}; // of the line
  isIn = false;
  #sentConsist = '';
  #busyUntil = 0;

  constructor(world, login, { address = '10.0.0.1', password = PASSWORD } = {}) {
    Object.assign(this, { world, login, address, password });
    this.connect();
  }

  connect() {
    this.attempts++;
    this.isIn = false;
    this.#sentConsist = '';
    const line = new Line(this.world, {
      onMessage: (message) => {
        if (line === this.line) this.#onMessage(message);
      },
      onClose: (code) => {
        if (line === this.line) this.#onClose(code);
      },
    });
    this.line = Object.assign(line, this.settings);
    this.world.sockets.add(line.socket);
    this.world.host.accept(line.socket, this.address);
    this.send({ type: 'auth', login: this.login, password: this.password, scenery: 'test.scn', last_seq: this.lastSeq ?? 0 });
  }

  #onMessage(message) {
    this.received.push({ ...message, at: this.world.clock.ms });
    if (message.seq) this.lastSeq = message.seq;
    if (message.type === 'auth_ok') this.isIn = true;
    if (message.type === 'auth_error' || message.type === 'kicked') this.givesUp = true;
  }

  #onClose(code) {
    this.closes.push(code);
    this.isIn = false;
    if (this.givesUp || (code >= 4001 && code <= 4003)) return;
    this.world.clock.at(Math.max(this.world.clock.ms, this.#busyUntil) + RECONNECT_MS, () => this.connect());
  }

  send(message) {
    const raw = Buffer.from(JSON.stringify(message));
    this.line.up(() => this.line.socket.emit('message', raw));
  }

  // The scenery is loaded: the train, if there is one, moves and its states go out, and a ping every 10 s.
  play(train = null) {
    this.train = train;
    const { clock, random } = this.world;
    const ping = () => {
      if (this.isIn && clock.ms >= this.#busyUntil) this.send({ type: 'ping', t: clock.ms });
      clock.at(clock.ms + 10000, ping);
    };
    clock.at(clock.ms + 10000, ping);
    if (!train) return;
    let last = clock.ms;
    const frame = () => {
      if (clock.ms >= this.#busyUntil) {
        this.train.move(Math.min(clock.ms - last, 250) / 1000);
        if (this.isIn) this.#sendTrain();
      }
      last = clock.ms;
      const next = Math.ceil(STATE_MS / this.frameMs) * this.frameMs + random() * 4;
      clock.at(Math.max(clock.ms + next, this.#busyUntil), frame);
    };
    frame();
  }

  #sendTrain() {
    const consist = JSON.stringify(this.train.vehicles);
    if (consist !== this.#sentConsist) this.send({ type: 'consist', vehicles: this.train.vehicles });
    this.#sentConsist = consist;
    this.send({ type: 'state', t: this.world.clock.ms, vehicles: this.train.states() });
  }

  // the game does nothing, while the system still answers the pings
  freeze(seconds) {
    this.#busyUntil = this.world.clock.ms + seconds * 1000;
  }

  // the whole computer does nothing; the connection is found lost when it wakes up
  sleep(seconds) {
    this.freeze(seconds);
    const { line } = this;
    line.cut = true;
    this.world.clock.at(this.#busyUntil, () => {
      if (line === this.line) this.#onClose(1006);
    });
  }

  // the line goes, which the game sees at once and the server only when no pong comes
  drop() {
    this.line.cut = true;
    this.#onClose(1006);
  }

  of(type) {
    return this.received.filter((message) => message.type === type);
  }

  // The longest time in s without a state of the other player, from the first one on.
  longestGap(other, from = 0) {
    const ids = new Set(other.of('auth_ok').map(({ playerId }) => playerId));
    const times = this.of('player_state').filter(({ playerId, at }) => ids.has(playerId) && at >= from).map(({ at }) => at);
    times.push(this.world.clock.ms);
    return Math.max(...times.slice(1).map((at, i) => at - times[i])) / 1000;
  }
}

export class World {
  sockets = new Set();
  #seed = 1;

  constructor(t, logins) {
    t.mock.method(console, 'log', () => {});
    this.clock = new Clock(t);
    const accounts = new Map(logins.map((login) => [login, { id: login, login, email: '', role: login.startsWith('Disp') ? 'dispatcher' : 'driver' }]));
    this.rooms = new RoomManager();
    this.host = new PlayerHost({
      rooms: this.rooms,
      accounts: {
        findById: (id) => accounts.get(id),
        verify: async (login, password) => {
          await new Promise((resolve) => {
            this.clock.at(this.clock.ms + 80, resolve);
          });
          return password === PASSWORD ? accounts.get(login) : null;
        },
      },
    });
    const beat = () => {
      const open = [...this.sockets].filter((socket) => socket.readyState === 1);
      this.sockets = new Set(open);
      PlayerHost.ping(open);
      this.clock.at(this.clock.ms + HEARTBEAT_MS, beat);
    };
    this.clock.at(this.clock.ms + HEARTBEAT_MS, beat);
  }

  // the same numbers in every run
  random = () => {
    this.#seed = (this.#seed * 48271) % 2147483647;
    return this.#seed / 2147483647;
  };
}
