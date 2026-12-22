import path from 'node:path';

export const MAX_ROOMS = 50;
export const MAX_PLAYERS_PER_ROOM = 64;
export const MAX_TOTAL_PLAYERS = 256;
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
    this.rooms = new Map(); // sceneryKey -> Map<playerId, session>
    this.players = new Map(); // playerId -> session
    this.chatLogs = new Map(); // sceneryKey -> Array<{ time, login, role, text }>
    this.trackMaps = new Map(); // sceneryKey -> Array<segment>
    this.dispatcherState = new Map(); // sceneryKey -> { events: Array<string>, lights: Map<string, Map<string, number>> }
    this.claimedVehicles = new Map(); // sceneryKey -> Map<vehicleName, playerId>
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
      this.dispatcherState.set(sceneryKey, { events: [], lights: new Map() });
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
    if (!claims) return vehicles;
    this.releasePlayerVehicles(sceneryKey, playerId);
    const accepted = [];
    for (const v of vehicles) {
      if (v.name) {
        const owner = claims.get(v.name);
        if (owner && owner !== playerId) {
          continue; // Owned by another player
        }
        claims.set(v.name, playerId);
      }
      accepted.push(v);
    }
    return accepted;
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

  recordDispatcherEvent(sceneryKey, eventName) {
    const st = this.dispatcherState.get(sceneryKey);
    if (!st || !eventName) return;
    const idx = st.events.indexOf(eventName);
    if (idx !== -1) {
      st.events.splice(idx, 1);
    }
    st.events.push(eventName);
    if (st.events.length > 500) st.events.shift();
  }

  recordDispatcherLight(sceneryKey, modelName, lightIdx, level) {
    const st = this.dispatcherState.get(sceneryKey);
    if (!st || !modelName) return;
    let modelMap = st.lights.get(modelName);
    if (!modelMap) {
      modelMap = new Map();
      st.lights.set(modelName, modelMap);
    }
    modelMap.set(String(lightIdx), Number(level));
  }

  getDispatcherState(sceneryKey) {
    const st = this.dispatcherState.get(sceneryKey);
    if (!st) return { events: [], lights: Object.create(null) };
    const lightsObj = Object.create(null);
    for (const [modelName, idxMap] of st.lights.entries()) {
      const inner = Object.create(null);
      for (const [idxStr, lvl] of idxMap.entries()) {
        inner[idxStr] = lvl;
      }
      lightsObj[modelName] = inner;
    }
    return { events: [...st.events], lights: lightsObj };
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

  findVehicleOwnerInRoom(sceneryKey, relDynamicPath) {
    const room = this.rooms.get(sceneryKey);
    if (!room) return null;
    const norm = relDynamicPath.toLowerCase();
    for (const session of room.values()) {
      for (const v of session.consist ?? []) {
        const prefix = `dynamic/${v.basedir}/`.toLowerCase();
        if (norm.startsWith(prefix)) {
          return session;
        }
      }
    }
    return null;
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
