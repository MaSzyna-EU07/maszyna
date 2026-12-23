/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import http from 'node:http';
import https from 'node:https';
import crypto from 'node:crypto';
import { WebSocketServer } from 'ws';
import { normalizeSceneryName } from './rooms.js';
import { validateClientMessage } from './protocol.js';

const MAX_AUTH_ATTEMPTS_PER_MIN = 10;
const MAX_ACCOUNT_FAILS_PER_MIN = 5;
const MAX_UNAUTH_CONNECTIONS = 64;
const MAX_UNAUTH_CONNECTIONS_PER_ADDRESS = 8;
const MAX_MESSAGES_PER_SEC = 80;
const TYPE_RATE_LIMITS = new Map([
  ['state', 30],
  ['chat', 5],
  ['consist', 2],
  ['radio_call', 5],
  ['radio_stop', 5],
  ['radio_msg', 5],
  ['dispatcher_event', 20],
  ['dispatcher_light', 20],
  ['track_map_chunk', 60],
]);
const MAX_TRACK_MAP_SEGMENTS = 50000;

function checkRateBucket(map, key, limit) {
  const now = Date.now();
  let entry = map.get(key);
  if (!entry || now > entry.resetAt) {
    entry = { count: 0, resetAt: now + 60000 };
    map.set(key, entry);
  }
  entry.count++;
  if (map.size > 5000) {
    for (const [k, v] of map.entries()) {
      if (now > v.resetAt) map.delete(k);
    }
  }
  return entry.count <= limit;
}

// The messages of one connection in the current second: all of them, and those of each type with a budget.
class MessageBudget {
  constructor() {
    this.windowStart = Date.now();
    this.total = 0;
    this.byType = new Map();
    this.answeredTypes = new Set();
  }

  roll() {
    const now = Date.now();
    if (now - this.windowStart >= 1000) {
      this.windowStart = now;
      this.total = 0;
      this.byType.clear();
      this.answeredTypes.clear();
    }
  }

  countMessage() {
    this.roll();
    this.total++;
    return this.total <= MAX_MESSAGES_PER_SEC;
  }

  take(type) {
    this.roll();
    const limit = TYPE_RATE_LIMITS.get(type);
    if (limit === undefined) return true;
    const count = (this.byType.get(type) ?? 0) + 1;
    this.byType.set(type, count);
    return count <= limit;
  }

  // true the first time in a second that a type goes over its budget: the sender is told once, not for every message
  firstRefusal(type) {
    if (this.answeredTypes.has(type)) return false;
    this.answeredTypes.add(type);
    return true;
  }

  msUntilNextWindow() {
    return Math.max(0, this.windowStart + 1000 - Date.now());
  }
}

// What the connections of one server share: the login limits and the count of connections that haven't logged in.
class ServerLimits {
  constructor() {
    this.authAttempts = new Map();
    this.accountFails = new Map();
    this.unauthTotal = 0;
    this.unauthByAddress = new Map();
  }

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

  // Failed logins are counted per account and address together, so that others can't lock the owner out.
  isLoginLocked(failKey) {
    const entry = this.accountFails.get(failKey);
    if (!entry) return false;
    if (Date.now() > entry.resetAt) {
      this.accountFails.delete(failKey);
      return false;
    }
    return entry.count >= MAX_ACCOUNT_FAILS_PER_MIN;
  }

  countLoginFailure(failKey) {
    checkRateBucket(this.accountFails, failKey, MAX_ACCOUNT_FAILS_PER_MIN);
  }

  clearLoginFailures(failKey) {
    this.accountFails.delete(failKey);
  }
}

// One player's connection, from before the login to its close.
class ClientConnection {
  constructor({ ws, remoteIp, accounts, rooms, limits }) {
    this.ws = ws;
    this.remoteIp = remoteIp;
    this.accounts = accounts;
    this.rooms = rooms;
    this.limits = limits;
    this.session = null;
    this.authInProgress = false;
    this.countedAsUnauth = true;
    this.budget = new MessageBudget();
    this.authTimeout = null;
    this.pendingTrackChunks = null;
    this.pendingConsist = null;
    this.pendingConsistTimer = null;
  }

  listen() {
    const { ws } = this;
    ws.isAlive = true;
    ws.on('pong', () => {
      ws.isAlive = true;
    });
    this.authTimeout = setTimeout(() => this.onAuthTimeout(), 10000);
    ws.on('message', (raw) => this.onMessage(raw));
    ws.on('close', () => this.onClose());
  }

  send(payload) {
    if (this.ws.readyState === 1) {
      this.ws.send(JSON.stringify(payload));
    }
  }

  leaveUnauthenticated() {
    if (this.countedAsUnauth) {
      this.countedAsUnauth = false;
      this.limits.removeUnauthenticated(this.remoteIp);
    }
  }

  onAuthTimeout() {
    if (this.session) return;
    try {
      this.ws.send(JSON.stringify({ type: 'auth_error', reason: 'Przekroczono czas autoryzacji.' }));
      this.ws.close(4001, 'Auth timeout');
    } catch {
      this.ws.terminate();
    }
  }

  async onMessage(raw) {
    try {
      if (this.session?.kicked) return;
      if (!this.budget.countMessage()) {
        this.ws.close(4008, 'Rate limit exceeded');
        return;
      }

      const msg = validateClientMessage(raw);
      if (!msg) return;

      if (msg.type === 'ping') {
        this.send({ type: 'pong', t: msg.t });
        return;
      }
      if (!this.session) {
        await this.handleAuth(msg);
        return;
      }
      if (!this.budget.take(msg.type)) {
        this.handleOverBudget(msg);
        return;
      }
      this.handleSessionMessage(msg);
    } catch (err) {
      console.error('[ws] Message handling error:', err.message);
    }
  }

  refuseAuth(reason, code, closeReason) {
    this.ws.send(JSON.stringify({ type: 'auth_error', reason }));
    this.ws.close(code, closeReason);
  }

  async handleAuth(msg) {
    if (msg.type !== 'auth') {
      this.refuseAuth('Wymagana autoryzacja.', 4001, 'Unauthorized');
      return;
    }
    if (this.authInProgress) {
      this.refuseAuth('Logowanie w toku.', 4001, 'Duplicate auth');
      return;
    }
    this.authInProgress = true;

    if (!checkRateBucket(this.limits.authAttempts, this.remoteIp, MAX_AUTH_ATTEMPTS_PER_MIN)) {
      this.refuseAuth('Zbyt wiele prób logowania. Spróbuj za minutę.', 4001, 'Rate limited');
      return;
    }

    const failKey = `${msg.login.toLowerCase()}\n${this.remoteIp}`;
    if (this.limits.isLoginLocked(failKey)) {
      this.refuseAuth('Konto tymczasowo zablokowane po błędnych próbach.', 4001, 'Account rate limited');
      return;
    }

    const scenery = normalizeSceneryName(msg.scenery);
    if (!scenery) {
      this.refuseAuth('Brak nazwy scenerii.', 4002, 'Missing scenery');
      return;
    }

    const capacityBefore = this.rooms.canJoin(scenery);
    if (!capacityBefore.ok) {
      this.refuseAuth(capacityBefore.reason, 4002, 'Room limit reached');
      return;
    }

    const verified = await this.accounts.verify(msg.login, msg.password);
    if (this.ws.readyState !== 1) return;
    if (!verified) {
      this.limits.countLoginFailure(failKey);
      this.refuseAuth('Nieprawidłowy login lub hasło.', 4001, 'Invalid credentials');
      return;
    }
    this.limits.clearLoginFailures(failKey);

    const capacityAfter = this.rooms.canJoin(scenery);
    if (!capacityAfter.ok) {
      this.refuseAuth(capacityAfter.reason, 4002, 'Room limit reached');
      return;
    }

    clearTimeout(this.authTimeout);
    this.leaveUnauthenticated();
    this.startSession(verified, scenery, msg.lastSeq);
  }

  startSession(verified, scenery, lastSeq) {
    const { rooms, ws } = this;
    for (const existing of rooms.findByLogin(verified.login)) {
      rooms.kickPlayer(existing.id, 'Zalogowano ponownie z innego połączenia.');
    }

    const session = {
      id: crypto.randomUUID(),
      accountId: verified.id,
      login: verified.login,
      email: verified.email,
      muted: Boolean(verified.muted),
      role: verified.role === 'dispatcher' ? 'dispatcher' : 'driver',
      adminStopped: false,
      kicked: false,
      scenery,
      sceneryKey: scenery,
      ip: this.remoteIp,
      connectedAt: new Date().toISOString(),
      lastUpdateAt: Date.now(),
      ws,
      consist: [],
      state: [],
    };
    this.session = session;
    rooms.join(session);

    const existingPlayers = rooms.getRoomPlayers(session.sceneryKey, session.id).map((p) => ({
      playerId: p.id,
      login: p.login,
      role: p.role,
      consist: p.consist,
      state: p.state,
    }));
    const dispatcherCount = rooms.getDispatcherCount(session.sceneryKey);

    this.send({
      type: 'auth_ok',
      playerId: session.id,
      login: session.login,
      muted: session.muted,
      role: session.role,
      scenery: session.sceneryKey,
      dispatcherCount,
      needTrackMap: !rooms.hasTrackMap(session.sceneryKey),
      players: existingPlayers,
    });
    // the dispatcher's changes the player hasn't applied yet, as the messages that relayed them
    for (const replayed of rooms.getDispatcherReplay(session.sceneryKey, lastSeq)) {
      this.send(replayed);
    }

    rooms.broadcast(
      session.sceneryKey,
      {
        type: 'player_joined',
        playerId: session.id,
        login: session.login,
        role: session.role,
      },
      session.id
    );
    rooms.broadcast(session.sceneryKey, {
      type: 'dispatcher_presence',
      count: dispatcherCount,
    });

    console.log(`[ws] + ${session.login} joined "${session.sceneryKey}" (${this.remoteIp})`);
  }

  // A consist over its budget is kept and relayed once the budget allows, as the client sends it only when it changes.
  // Other messages over their budget are refused, and the sender is told.
  handleOverBudget(msg) {
    if (msg.type === 'consist') {
      this.pendingConsist = msg.vehicles;
      this.pendingConsistTimer ??= setTimeout(() => this.flushPendingConsist(), this.budget.msUntilNextWindow());
      return;
    }
    if (this.budget.firstRefusal(msg.type)) {
      this.send({ type: 'rejected', what: msg.type, reason: 'rate' });
    }
  }

  flushPendingConsist() {
    this.pendingConsistTimer = null;
    if (!this.pendingConsist || !this.session || this.session.kicked) return;
    if (!this.budget.take('consist')) {
      this.pendingConsistTimer = setTimeout(() => this.flushPendingConsist(), this.budget.msUntilNextWindow());
      return;
    }
    const vehicles = this.pendingConsist;
    this.pendingConsist = null;
    this.relayConsist(vehicles);
  }

  dropPendingConsist() {
    clearTimeout(this.pendingConsistTimer);
    this.pendingConsistTimer = null;
    this.pendingConsist = null;
  }

  handleSessionMessage(msg) {
    switch (msg.type) {
      case 'consist':
        this.dropPendingConsist();
        this.relayConsist(msg.vehicles);
        break;
      case 'state':
        this.relayState(msg);
        break;
      case 'chat':
        this.relayChat(msg);
        break;
      case 'track_map_chunk':
        this.collectTrackMapChunk(msg);
        break;
      case 'dispatcher_event':
        this.relayDispatcherEvent(msg);
        break;
      case 'dispatcher_light':
        this.relayDispatcherLight(msg);
        break;
      case 'radio_call':
        this.relayFromPlayer({ type: 'radio_call', call: msg.call, channel: msg.channel, pos: msg.pos });
        break;
      case 'radio_stop':
        this.relayFromPlayer({ type: 'radio_stop', channel: msg.channel, pos: msg.pos });
        break;
      case 'radio_msg':
        this.relayFromPlayer({ type: 'radio_msg', channel: msg.channel, sound: msg.sound, pos: msg.pos });
        break;
      default:
        break;
    }
  }

  relayFromPlayer({ type, ...fields }) {
    const { session } = this;
    this.rooms.broadcast(
      session.sceneryKey,
      { type, playerId: session.id, login: session.login, ...fields },
      session.id
    );
  }

  relayConsist(vehicles) {
    const { session } = this;
    const { accepted, rejected } = this.rooms.claimConsistVehicles(session.sceneryKey, session.id, vehicles);
    session.consist = accepted;
    if (rejected.length > 0) {
      this.send({
        type: 'consist_rejected',
        vehicles: rejected,
        reason: `Pojazd zajęty przez innego gracza: ${rejected.join(', ')}`,
      });
    }
    this.rooms.broadcast(
      session.sceneryKey,
      {
        type: 'player_consist',
        playerId: session.id,
        login: session.login,
        vehicles: session.consist,
      },
      session.id
    );
  }

  relayState(msg) {
    const { session } = this;
    session.state = msg.vehicles;
    session.lastUpdateAt = Date.now();
    this.rooms.broadcast(
      session.sceneryKey,
      {
        type: 'player_state',
        playerId: session.id,
        t: msg.t,
        vehicles: session.state,
      },
      session.id,
      { droppable: true }
    );
  }

  relayChat(msg) {
    const { session } = this;
    const acc = this.accounts.findById(session.accountId);
    const isMuted = acc ? Boolean(acc.muted) : Boolean(session.muted);
    session.muted = isMuted;
    if (isMuted) {
      this.send({
        type: 'chat_error',
        reason: 'Twoje konto jest wyciszone (mute). Możesz tylko odbierać wiadomości.',
      });
      return;
    }
    if (!msg.text) return;
    const time = new Date().toISOString();
    this.rooms.appendChat(session.sceneryKey, {
      time,
      login: session.login,
      role: session.role,
      text: msg.text,
    });
    this.rooms.broadcast(session.sceneryKey, {
      type: 'chat',
      playerId: session.id,
      login: session.login,
      role: session.role,
      text: msg.text,
      time,
    });
  }

  collectTrackMapChunk(msg) {
    const { sceneryKey } = this.session;
    if (this.rooms.hasTrackMap(sceneryKey)) return;
    if (this.pendingTrackChunks?.length !== msg.total) {
      this.pendingTrackChunks = new Array(msg.total).fill(null);
    }
    this.pendingTrackChunks[msg.chunk] = msg.segments;
    if (this.pendingTrackChunks.includes(null)) return;
    this.rooms.setTrackMap(sceneryKey, this.pendingTrackChunks.flat().slice(0, MAX_TRACK_MAP_SEGMENTS));
    this.pendingTrackChunks = null;
  }

  relayDispatcherEvent(msg) {
    const { session } = this;
    if (session.role !== 'dispatcher') return;
    const seq = this.rooms.recordDispatcherEvent(session.sceneryKey, msg.event, session.login);
    if (seq === null) return;
    this.rooms.broadcast(
      session.sceneryKey,
      { type: 'dispatcher_event', event: msg.event, by: session.login, seq },
      session.id
    );
  }

  relayDispatcherLight(msg) {
    const { session } = this;
    if (session.role !== 'dispatcher') return;
    const seq = this.rooms.recordDispatcherLight(session.sceneryKey, msg.model, msg.index, msg.level, session.login);
    if (seq === null) return;
    this.rooms.broadcast(
      session.sceneryKey,
      { type: 'dispatcher_light', model: msg.model, index: msg.index, level: msg.level, by: session.login, seq },
      session.id
    );
  }

  onClose() {
    clearTimeout(this.authTimeout);
    this.dropPendingConsist();
    this.leaveUnauthenticated();
    if (!this.session) return;
    const { rooms } = this;
    const removed = rooms.leave(this.session.id);
    if (removed) {
      rooms.broadcast(
        removed.sceneryKey,
        {
          type: 'player_left',
          playerId: removed.id,
          login: removed.login,
        },
        removed.id
      );
      rooms.broadcast(removed.sceneryKey, {
        type: 'dispatcher_presence',
        count: rooms.getDispatcherCount(removed.sceneryKey),
      });
      console.log(`[ws] - ${removed.login} left "${removed.sceneryKey}"`);
    }
    this.session = null;
  }
}

export function createWsServer({ port, host = '127.0.0.1', tlsOptions = null, accounts, rooms }) {
  const refuseHttp = (_req, res) => {
    res.writeHead(426, { 'Content-Type': 'text/plain' });
    res.end('WebSocket upgrade required');
  };
  const httpServer = tlsOptions ? https.createServer(tlsOptions, refuseHttp) : http.createServer(refuseHttp);

  const wss = new WebSocketServer({
    server: httpServer,
    maxPayload: 512 * 1024,
  });

  const limits = new ServerLimits();

  const heartbeatInterval = setInterval(() => {
    for (const ws of wss.clients) {
      if (ws.isAlive === false) {
        ws.terminate();
        continue;
      }
      ws.isAlive = false;
      ws.ping();
    }
  }, 15000);

  wss.on('close', () => {
    clearInterval(heartbeatInterval);
  });

  wss.on('connection', (ws, req) => {
    // first, so that an error on a connection refused below can't end the process
    ws.on('error', (err) => {
      console.error('[ws] Socket error:', err.message);
    });
    const remoteIp = req.socket?.remoteAddress || 'unknown';
    if (!limits.tryAddUnauthenticated(remoteIp)) {
      ws.close(4008, 'Too many pending connections');
      return;
    }
    new ClientConnection({ ws, remoteIp, accounts, rooms, limits }).listen();
  });

  httpServer.listen(port, host, () => {
    const proto = tlsOptions ? 'wss' : 'ws';
    console.log(`[ws] WebSocket multiplayer server listening on ${proto}://${host}:${port}`);
  });

  return {
    port: () => httpServer.address()?.port ?? port,
    close: (cb) => {
      wss.close(() => {
        httpServer.close(cb);
      });
    },
  };
}
