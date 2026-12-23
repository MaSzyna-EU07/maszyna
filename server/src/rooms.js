/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import path from 'node:path';

export const MAX_ROOMS = 50;
export const MAX_PLAYERS_PER_ROOM = 64;
export const MAX_TOTAL_PLAYERS = 256;
const MAX_LIGHT_MODELS_PER_ROOM = 1000;
const MAX_DISPATCHER_EVENT_LOG = 4096;
const HIGH_WATERMARK_BYTES = 2 * 1024 * 1024;
const CRITICAL_WATERMARK_BYTES = 8 * 1024 * 1024;

export function normalizeSceneryName(scenery) {
  const normalized = String(scenery ?? '')
    .trim()
    .replace(/\\/g, '/');
  if (!normalized) return '';
  return path.posix.basename(normalized).toLowerCase();
}

export class RoomManager {
  constructor() {
    this.rooms = new Map();
    this.players = new Map();
    this.chatLogs = new Map();
    this.trackMaps = new Map();
    this.dispatcherState = new Map();
    this.claimedVehicles = new Map();
    // one counter for the whole server, so that a room made again continues above the numbers it gave before
    this.lastDispatcherSeq = 0;
  }

  canJoin(sceneryKey) {
    if (this.players.size >= MAX_TOTAL_PLAYERS) {
      return { ok: false, reason: 'Serwer osiągnął limit graczy.' };
    }
    const existingRoom = this.rooms.get(sceneryKey);
    if (!existingRoom && this.rooms.size >= MAX_ROOMS) {
      return { ok: false, reason: 'Serwer osiągnął limit aktywnych pokoi.' };
    }
    if (existingRoom && existingRoom.size >= MAX_PLAYERS_PER_ROOM) {
      return { ok: false, reason: 'Pokój tej scenerii jest pełny.' };
    }
    return { ok: true };
  }

  join(session) {
    const sceneryKey = normalizeSceneryName(session.scenery);
    if (!sceneryKey) {
      throw new Error('Brak nazwy scenerii.');
    }
    session.sceneryKey = sceneryKey;

    if (!this.rooms.has(sceneryKey)) {
      this.rooms.set(sceneryKey, new Map());
      this.chatLogs.set(sceneryKey, []);
      this.dispatcherState.set(sceneryKey, { events: [], trimmedThrough: 0, lights: new Map() });
      this.claimedVehicles.set(sceneryKey, new Map());
    }
    const room = this.rooms.get(sceneryKey);
    room.set(session.id, session);
    this.players.set(session.id, session);
    return room;
  }

  leave(playerId) {
    const session = this.players.get(playerId);
    if (!session) return null;

    this.players.delete(playerId);
    this.releasePlayerVehicles(session.sceneryKey, playerId);

    const room = this.rooms.get(session.sceneryKey);
    if (room) {
      room.delete(playerId);
      if (room.size === 0) {
        this.rooms.delete(session.sceneryKey);
        this.chatLogs.delete(session.sceneryKey);
        this.trackMaps.delete(session.sceneryKey);
        this.dispatcherState.delete(session.sceneryKey);
        this.claimedVehicles.delete(session.sceneryKey);
      }
    }
    return session;
  }

  claimConsistVehicles(sceneryKey, playerId, vehicles) {
    const claims = this.claimedVehicles.get(sceneryKey);
    if (!claims) return { accepted: vehicles, rejected: [] };
    this.releasePlayerVehicles(sceneryKey, playerId);
    const accepted = [];
    const rejected = [];
    for (const v of vehicles) {
      if (v.name) {
        const owner = claims.get(v.name);
        if (owner && owner !== playerId) {
          rejected.push(v.name);
          continue;
        }
        claims.set(v.name, playerId);
      }
      accepted.push(v);
    }
    return { accepted, rejected };
  }

  releasePlayerVehicles(sceneryKey, playerId) {
    const claims = this.claimedVehicles.get(sceneryKey);
    if (!claims) return;
    for (const [vehName, owner] of claims.entries()) {
      if (owner === playerId) {
        claims.delete(vehName);
      }
    }
  }

  getDispatcherCount(sceneryKey) {
    const room = this.rooms.get(sceneryKey);
    if (!room) return 0;
    let count = 0;
    for (const s of room.values()) {
      if (s.role === 'dispatcher') count++;
    }
    return count;
  }

  nextDispatcherSeq() {
    this.lastDispatcherSeq += 1;
    return this.lastDispatcherSeq;
  }

  // Logs a relayed dispatcher event and returns its seq, or null outside a room.
  recordDispatcherEvent(sceneryKey, eventName, by) {
    const st = this.dispatcherState.get(sceneryKey);
    if (!st || !eventName) return null;
    const seq = this.nextDispatcherSeq();
    st.events.push({ seq, event: eventName, by });
    if (st.events.length > MAX_DISPATCHER_EVENT_LOG) {
      st.trimmedThrough = st.events.shift().seq;
    }
    return seq;
  }

  // Keeps the latest level of a light and returns the seq of the change, or null outside a room.
  // A change past the limit of models is still numbered and relayed, but not kept.
  recordDispatcherLight(sceneryKey, modelName, lightIdx, level, by) {
    const st = this.dispatcherState.get(sceneryKey);
    if (!st || !modelName) return null;
    const seq = this.nextDispatcherSeq();
    let modelMap = st.lights.get(modelName);
    if (!modelMap) {
      if (st.lights.size >= MAX_LIGHT_MODELS_PER_ROOM) {
        return seq;
      }
      modelMap = new Map();
      st.lights.set(modelName, modelMap);
    }
    modelMap.set(lightIdx, { seq, model: modelName, index: lightIdx, level: Number(level), by });
    return seq;
  }

  // The logged events and the stored lights numbered above lastSeq, as the messages that relayed them, in seq order.
  // When the log no longer reaches back to lastSeq + 1, or lastSeq is from before the server started, all of them.
  getDispatcherReplay(sceneryKey, lastSeq = 0) {
    const st = this.dispatcherState.get(sceneryKey);
    if (!st) return [];
    const from = st.trimmedThrough > lastSeq || lastSeq > this.lastDispatcherSeq ? 0 : lastSeq;
    const out = [];
    for (const e of st.events) {
      if (e.seq > from) out.push({ type: 'dispatcher_event', event: e.event, by: e.by, seq: e.seq });
    }
    for (const modelMap of st.lights.values()) {
      for (const l of modelMap.values()) {
        if (l.seq > from) {
          out.push({ type: 'dispatcher_light', model: l.model, index: l.index, level: l.level, by: l.by, seq: l.seq });
        }
      }
    }
    return out.sort((a, b) => a.seq - b.seq);
  }

  hasTrackMap(sceneryKey) {
    return this.trackMaps.has(sceneryKey);
  }

  setTrackMap(sceneryKey, segments) {
    if (!this.rooms.has(sceneryKey) || this.trackMaps.has(sceneryKey)) return;
    if (!Array.isArray(segments)) return;
    this.trackMaps.set(sceneryKey, segments.slice(0, 50000));
  }

  getTrackMap(sceneryKey) {
    return this.trackMaps.get(sceneryKey) ?? null;
  }

  appendChat(sceneryKey, entry) {
    const log = this.chatLogs.get(sceneryKey);
    if (!log) return;
    log.push(entry);
    if (log.length > 500) {
      log.shift();
    }
  }

  getRoomPlayers(sceneryKey, excludePlayerId = null) {
    const room = this.rooms.get(sceneryKey);
    if (!room) return [];
    const list = [];
    for (const [id, session] of room.entries()) {
      if (id !== excludePlayerId) {
        list.push(session);
      }
    }
    return list;
  }

  broadcast(sceneryKey, payload, excludePlayerId = null, { droppable = false } = {}) {
    const room = this.rooms.get(sceneryKey);
    if (!room) return;
    const raw = typeof payload === 'string' ? payload : JSON.stringify(payload);
    for (const [id, session] of room.entries()) {
      if (id === excludePlayerId || session.kicked) continue;
      if (session.ws.readyState !== 1) continue;
      if (session.ws.bufferedAmount > CRITICAL_WATERMARK_BYTES) {
        session.ws.terminate();
        continue;
      }
      if (droppable && session.ws.bufferedAmount > HIGH_WATERMARK_BYTES) {
        continue;
      }
      session.ws.send(raw);
    }
  }

  findByAccountId(accountId) {
    const matches = [];
    for (const session of this.players.values()) {
      if (session.accountId === accountId) {
        matches.push(session);
      }
    }
    return matches;
  }

  findByLogin(login) {
    const needle = String(login ?? '').trim().toLowerCase();
    const matches = [];
    for (const session of this.players.values()) {
      if (session.login.toLowerCase() === needle) {
        matches.push(session);
      }
    }
    return matches;
  }

  kickPlayer(playerId, reason = 'Rozłączono przez administratora.') {
    const session = this.players.get(playerId);
    if (!session) return false;

    session.kicked = true;
    const wasDispatcher = session.role === 'dispatcher';
    try {
      if (session.ws.readyState === 1) {
        session.ws.send(JSON.stringify({ type: 'kicked', reason }));
      }
      session.ws.close(4003, reason);
    } catch {
      try {
        session.ws.terminate();
      } catch {
        // ignore
      }
    }

    const removed = this.leave(playerId);
    if (removed) {
      this.broadcast(
        removed.sceneryKey,
        { type: 'player_left', playerId: removed.id, login: removed.login },
        removed.id
      );
      if (wasDispatcher) {
        this.broadcast(removed.sceneryKey, {
          type: 'dispatcher_presence',
          count: this.getDispatcherCount(removed.sceneryKey),
        });
      }
    }
    return true;
  }

  getStatus() {
    const rooms = [];
    for (const [scenery, room] of this.rooms.entries()) {
      const players = [];
      for (const session of room.values()) {
        const lead = Array.isArray(session.state) && session.state.length > 0 ? session.state[0] : null;
        const consistDesc = Array.isArray(session.consist)
          ? session.consist.map((v) => v.typename || v.basedir || '?').join(' + ')
          : '';
        players.push({
          id: session.id,
          login: session.login,
          email: session.email,
          role: session.role === 'dispatcher' ? 'dispatcher' : 'driver',
          adminStopped: Boolean(session.adminStopped),
          ip: session.ip,
          scenery: session.sceneryKey,
          connectedAt: session.connectedAt,
          lastUpdateAt: session.lastUpdateAt,
          consist: consistDesc,
          vehicleCount: Array.isArray(session.consist) ? session.consist.length : 0,
          speedKmh: lead ? Number((lead.vel ?? 0).toFixed(1)) : 0,
          pos: lead ? lead.pos : null,
        });
      }
      rooms.push({
        scenery,
        playerCount: players.length,
        dispatcherCount: this.getDispatcherCount(scenery),
        hasTrackMap: this.hasTrackMap(scenery),
        players,
        chatLog: this.chatLogs.get(scenery) ?? [],
      });
    }
    return {
      totalPlayers: this.players.size,
      totalRooms: this.rooms.size,
      rooms,
    };
  }
}
