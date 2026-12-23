/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import crypto from 'node:crypto';
import { WebSocketServer } from 'ws';
import { HashingBusyError } from './cryptoUtil.js';
import {
  AUTH_TIMEOUT_MS,
  CLOSE_TIMEOUT_MS,
  HEARTBEAT_MS,
  HTTP_TIMEOUTS,
  MAX_AUTH_MESSAGE_BYTES,
  MAX_FRAGMENTS,
  MAX_MESSAGE_BYTES,
  RADIO_RANGE_FROM_TRAIN,
  SOCKETS,
} from './limits.js';
import { MovementGuard } from './movement.js';
import { addressKey, clientAddress, createGuardedServer } from './net.js';
import { validateClientMessage } from './protocol.js';
import { normalizeSceneryName, sendBounded } from './rooms.js';
import { MessageBudget, ServerLimits } from './serverLimits.js';
import { logSafe } from './text.js';

// One player's connection, from before the login to its close.
class ClientConnection {
  constructor({ ws, remoteIp, accounts, rooms, limits, authTimeoutMs }) {
    this.ws = ws;
    this.remoteIp = remoteIp;
    this.addressKey = addressKey(remoteIp);
    this.authTimeoutMs = authTimeoutMs;
    this.accounts = accounts;
    this.rooms = rooms;
    this.limits = limits;
    this.session = null;
    this.authInProgress = false;
    this.countedAsUnauth = true;
    this.budget = new MessageBudget();
    this.movement = new MovementGuard();
    this.authTimeout = null;
    this.pendingConsist = null;
    this.pendingConsistTimer = null;
  }

  listen() {
    const { ws } = this;
    ws.isAlive = true;
    ws.on('pong', () => {
      ws.isAlive = true;
    });
    this.authTimeout = setTimeout(() => this.onAuthTimeout(), this.authTimeoutMs);
    ws.on('message', (raw) => this.onMessage(raw));
    ws.on('close', () => this.guarded(() => this.onClose()));
  }

  // An error in what one connection does must not end the server for the others.
  guarded(action) {
    try {
      action();
    } catch (err) {
      console.error('[ws] Connection error:', logSafe(err?.message));
    }
  }

  send(payload) {
    sendBounded(this.ws, JSON.stringify(payload));
  }

  reject(what, reason) {
    if (this.budget.firstRefusal(what)) this.send({ type: 'rejected', what, reason });
  }

  leaveUnauthenticated() {
    if (this.countedAsUnauth) {
      this.countedAsUnauth = false;
      this.limits.removeUnauthenticated(this.addressKey);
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
      // after close() messages still come until the other side answers
      if (this.ws.readyState !== 1 || this.session?.kicked) return;
      if (!this.budget.countMessage(raw.length)) {
        this.ws.close(4008, 'Rate limit exceeded');
        return;
      }

      if (!this.session) {
        await this.handleAuth(raw.length <= MAX_AUTH_MESSAGE_BYTES ? validateClientMessage(raw) : null);
        return;
      }
      const msg = validateClientMessage(raw);
      if (!msg) return;
      if (msg.type === 'ping') {
        this.send({ type: 'pong', t: msg.t });
        return;
      }
      if (!this.budget.take(msg.type)) {
        this.handleOverBudget(msg);
        return;
      }
      this.handleSessionMessage(msg);
    } catch (err) {
      console.error('[ws] Message handling error:', logSafe(err?.message));
    }
  }

  refuseAuth(reason, code, closeReason) {
    this.ws.send(JSON.stringify({ type: 'auth_error', reason }));
    this.ws.close(code, closeReason);
  }

  async handleAuth(msg) {
    if (msg?.type !== 'auth') {
      this.refuseAuth('Wymagana autoryzacja.', 4001, 'Unauthorized');
      return;
    }
    if (this.authInProgress) {
      this.refuseAuth('Logowanie w toku.', 4001, 'Duplicate auth');
      return;
    }
    this.authInProgress = true;

    const { logins } = this.limits;
    const locked = logins.begin(msg.login, this.addressKey);
    if (locked === 'address') {
      this.refuseAuth('Zbyt wiele prób logowania. Spróbuj za minutę.', 4001, 'Rate limited');
      return;
    }
    if (locked) {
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

    const verified = await this.verifyPassword(msg);
    if (this.ws.readyState !== 1) return;
    if (!verified) {
      this.refuseAuth('Nieprawidłowy login lub hasło.', 4001, 'Invalid credentials');
      return;
    }
    logins.succeeded(msg.login, this.addressKey);
    if (this.limits.isBlocked(verified.id)) {
      this.refuseAuth('Konto zablokowane na kilka minut za niemożliwe ruchy pociągu.', 4001, 'Account blocked');
      return;
    }

    const capacityAfter = this.rooms.canJoin(scenery);
    if (!capacityAfter.ok) {
      this.refuseAuth(capacityAfter.reason, 4002, 'Room limit reached');
      return;
    }

    clearTimeout(this.authTimeout);
    this.leaveUnauthenticated();
    this.startSession(verified, scenery, msg.lastSeq);
  }

  // The account, or null. When too many passwords are being checked the connection is closed without an answer to the login,
  // so that the game tries again by itself.
  async verifyPassword({ login, password }) {
    try {
      return await this.accounts.verify(login, password);
    } catch (err) {
      if (!(err instanceof HashingBusyError)) throw err;
      this.limits.logins.cancelled(login, this.addressKey);
      this.ws.close(4008, 'Server busy');
      return null;
    }
  }

  startSession(verified, scenery, lastSeq) {
    const { rooms, ws } = this;
    for (const existing of rooms.findByAccountId(verified.id)) {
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
      this.pendingConsistTimer ??= this.schedulePendingConsist();
      return;
    }
    this.reject(msg.type, 'rate');
  }

  schedulePendingConsist() {
    return setTimeout(() => this.guarded(() => this.flushPendingConsist()), this.budget.msUntilNextConsist());
  }

  flushPendingConsist() {
    this.pendingConsistTimer = null;
    if (!this.pendingConsist || !this.session || this.session.kicked) return;
    if (!this.budget.take('consist')) {
      this.pendingConsistTimer = this.schedulePendingConsist();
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
        this.rooms.addTrackMapChunk(this.session.sceneryKey, this.session.id, msg);
        break;
      case 'dispatcher_event':
        this.relayDispatcherEvent(msg);
        break;
      case 'dispatcher_light':
        this.relayDispatcherLight(msg);
        break;
      case 'radio_call':
        this.relayRadio({ type: 'radio_call', call: msg.call, channel: msg.channel, pos: msg.pos });
        break;
      case 'radio_stop':
        this.relayRadio({ type: 'radio_stop', channel: msg.channel, pos: msg.pos });
        break;
      case 'radio_msg':
        this.relayRadio({ type: 'radio_msg', channel: msg.channel, sound: msg.sound, pos: msg.pos });
        break;
      default:
        break;
    }
  }

  // The radio is heard, and a Radio-Stop obeyed, near its position: it can only be where the player's train is.
  relayRadio({ type, ...fields }) {
    const { session } = this;
    const isNear = ({ pos }) => Math.hypot(...pos.map((n, i) => n - fields.pos[i])) <= RADIO_RANGE_FROM_TRAIN;
    if (!session.state.some(isNear)) {
      this.reject(type, 'position');
      return;
    }
    this.rooms.broadcast(
      session.sceneryKey,
      { type, playerId: session.id, login: session.login, ...fields },
      session.id
    );
  }

  relayConsist(vehicles) {
    const { session, rooms } = this;
    if (!this.limits.vehicleLoads.take(session.accountId, vehicles)) {
      this.reject('consist', 'vehicles');
      return;
    }
    const { accepted, rejected, roomFull } = rooms.claimConsistVehicles(session.sceneryKey, session.id, vehicles);
    const changed = JSON.stringify(accepted) !== JSON.stringify(session.consist);
    session.consist = accepted;
    this.movement.setConsist(accepted);
    this.tellRefusedVehicles(rejected, roomFull);
    if (!changed) return;
    rooms.broadcast(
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

  tellRefusedVehicles(rejected, roomFull) {
    if (rejected.length > 0) {
      const more = rejected.length > 5 ? ', …' : '';
      this.send({
        type: 'consist_rejected',
        vehicles: rejected,
        reason: `Pojazd zajęty przez innego gracza: ${rejected.slice(0, 5).join(', ')}${more}`,
      });
    } else if (roomFull) {
      this.send({ type: 'consist_rejected', vehicles: [], reason: 'Za dużo pojazdów graczy na tej scenerii.' });
    }
  }

  relayState(msg) {
    const { session } = this;
    const vehicles = this.movement.ownVehicles(msg.vehicles);
    if (vehicles.length === 0) return;
    const verdict = this.movement.check(msg.vehicles);
    if (verdict === 'banned') {
      this.disconnectForMovement();
      return;
    }
    if (verdict !== 'ok') {
      this.reject('state', 'movement');
      return;
    }
    session.state = vehicles;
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

  disconnectForMovement() {
    const { session } = this;
    console.warn(`[ws] ! ${logSafe(session.login)} disconnected: impossible movement of the train (${this.remoteIp})`);
    this.limits.blockAccount(session.accountId);
    this.rooms.kickPlayer(session.id, 'Ruch pociągu nie zgadza się z jego prędkością (przyspieszony czas albo przenoszenie pociągu).');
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

// The game never sends Origin; browsers always do. A web page can't use this server, so none may try with a visitor's address.
function refuseBrowsers({ origin }, done) {
  done(!origin, 403, 'Forbidden');
}

export function createWsServer({
  port,
  host = '127.0.0.1',
  tlsOptions = null,
  trustProxy = false,
  accounts,
  rooms,
  authTimeoutMs = AUTH_TIMEOUT_MS,
  httpTimeouts = HTTP_TIMEOUTS,
}) {
  const refuseHttp = (_req, res) => {
    res.writeHead(426, { 'Content-Type': 'text/plain', Connection: 'close' });
    res.end('WebSocket upgrade required');
  };
  const { total, perAddress } = SOCKETS.game;
  const httpServer = createGuardedServer({
    tlsOptions,
    handler: refuseHttp,
    // behind a proxy all of them come from its address
    sockets: { total, perAddress: trustProxy ? total : perAddress },
    timeouts: httpTimeouts,
  });

  const wss = new WebSocketServer({
    server: httpServer,
    maxPayload: MAX_MESSAGE_BYTES,
    maxFragments: MAX_FRAGMENTS,
    closeTimeout: CLOSE_TIMEOUT_MS,
    perMessageDeflate: false,
    verifyClient: refuseBrowsers,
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
  }, HEARTBEAT_MS);

  wss.on('close', () => {
    clearInterval(heartbeatInterval);
  });

  wss.on('connection', (ws, req) => {
    // first, so that an error on a connection refused below can't end the process
    ws.on('error', (err) => {
      console.error('[ws] Socket error:', logSafe(err.message));
    });
    const remoteIp = clientAddress(req, trustProxy);
    if (!limits.tryAddUnauthenticated(addressKey(remoteIp))) {
      ws.close(4008, 'Too many pending connections');
      return;
    }
    new ClientConnection({ ws, remoteIp, accounts, rooms, limits, authTimeoutMs }).listen();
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
