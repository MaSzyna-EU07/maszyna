/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import path from 'node:path';
import {
  CRITICAL_WATERMARK_BYTES,
  FAR_STATES,
  HIGH_WATERMARK_BYTES,
  LOADING_STATES,
  MAX_CHAT_LOG,
  MAX_DISPATCHER_EVENT_LOG,
  MAX_LIGHT_MODELS_PER_ROOM,
  MAX_PLAYERS_PER_ROOM,
  MAX_ROOMS,
  MAX_TOTAL_PLAYERS,
  MAX_TRACK_MAP_SEGMENTS,
  MAX_VEHICLES_PER_ROOM,
  ROOM_KEEP_MS,
} from './limits.js';
import { REASONS } from './playerMessages.js';
import { isSafeRelativePath } from './protocol.js';
import { monotonicNow } from './rateLimiter.js';
import { truncateUtf8 } from './text.js';

const TRACK_MAP_UPLOAD_MS = 30 * 1000;

// Sends to a client that may not be reading: what can be left out is, then the client is disconnected, so that the messages
// waiting for it don't fill the memory. `raw` is the text of the message, or a buffer with it.
export function sendBounded(ws, raw, droppable = false) {
  if (ws.readyState !== 1) return;
  if (ws.bufferedAmount > CRITICAL_WATERMARK_BYTES) {
    ws.terminate();
    return;
  }
  if (droppable && ws.bufferedAmount > HIGH_WATERMARK_BYTES) return;
  ws.send(raw, { binary: false });
}

// Whether a player of the room gets the `turn`-th state of the sender.
function getsState(receiver, sender, turn) {
  if (receiver.loading) return turn % LOADING_STATES.every === 0;
  const [here] = receiver.state;
  const [there] = sender.state;
  // one without a train (a dispatcher, a passenger) may be looking anywhere
  if (!here || !there) return true;
  const apart = Math.hypot(here.pos[0] - there.pos[0], here.pos[2] - there.pos[2]);
  return apart <= FAR_STATES.distance || turn % FAR_STATES.every === 0;
}

function describePlayer(session) {
  const [lead] = session.state;
  return {
    id: session.id,
    login: session.login,
    email: session.email,
    role: session.role,
    adminStopped: Boolean(session.adminStopped),
    ip: session.ip,
    scenery: session.sceneryKey,
    connectedAt: session.connectedAt,
    lastUpdateAt: session.lastUpdateAt,
    consist: session.consist.map((v) => v.typename).join(' + '),
    vehicleCount: session.consist.length,
    speedKmh: lead ? Number(lead.vel.toFixed(1)) : 0,
    pos: lead ? lead.pos : null,
  };
}

export function normalizeSceneryName(scenery) {
  const normalized = String(scenery ?? '')
    .trim()
    .replaceAll('\\', '/');
  if (!normalized) return '';
  const name = path.posix.basename(normalized).toLowerCase();
  // the name of the room goes to the log, the panel and the other players
  return isSafeRelativePath(name) ? name : '';
}

export class RoomManager {
  rooms = new Map();
  emptyRooms = new Map(); // the timers that end them, the oldest first
  players = new Map();
  chatLogs = new Map();
  trackMaps = new Map();
  trackMapUploads = new Map();
  dispatcherState = new Map();
  claimedVehicles = new Map();
  // one counter for the whole server, so that a room made again continues above the numbers it gave before
  lastDispatcherSeq = 0;

  // null when the account can join, else the code of the reason. A session it already has, as after a dropped line, ends when
  // it does, so that one doesn't count.
  refusalToJoin(sceneryKey, accountId) {
    const isOther = (session) => session.accountId !== accountId;
    if ([...this.players.values()].filter(isOther).length >= MAX_TOTAL_PLAYERS) return 'server_full';
    const room = this.rooms.get(sceneryKey);
    if (!room && this.rooms.size - this.emptyRooms.size >= MAX_ROOMS) return 'too_many_rooms';
    if (room && [...room.values()].filter(isOther).length >= MAX_PLAYERS_PER_ROOM) return 'room_full';
    return null;
  }

  join(session) {
    const sceneryKey = normalizeSceneryName(session.scenery);
    if (!sceneryKey) {
      throw new Error('No name of the scenery');
    }
    session.sceneryKey = sceneryKey;

    clearTimeout(this.emptyRooms.get(sceneryKey));
    this.emptyRooms.delete(sceneryKey);
    if (!this.rooms.has(sceneryKey)) {
      if (this.rooms.size >= MAX_ROOMS && this.emptyRooms.size > 0) this.endRoom(this.emptyRooms.keys().next().value);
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
        const timer = setTimeout(() => this.endRoom(session.sceneryKey), ROOM_KEEP_MS);
        timer.unref();
        this.emptyRooms.set(session.sceneryKey, timer);
      }
    }
    return session;
  }

  endRoom(sceneryKey) {
    clearTimeout(this.emptyRooms.get(sceneryKey));
    for (const map of [
      this.emptyRooms,
      this.rooms,
      this.chatLogs,
      this.trackMaps,
      this.trackMapUploads,
      this.dispatcherState,
      this.claimedVehicles,
    ]) {
      map.delete(sceneryKey);
    }
  }

  claimConsistVehicles(sceneryKey, playerId, vehicles) {
    const claims = this.claimedVehicles.get(sceneryKey);
    if (!claims) return { accepted: vehicles, rejected: [], roomFull: false };
    this.releasePlayerVehicles(sceneryKey, playerId);
    const free = MAX_VEHICLES_PER_ROOM - this.countOthersVehicles(sceneryKey, playerId);
    const accepted = [];
    const rejected = [];
    for (const v of vehicles.slice(0, Math.max(0, free))) {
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
    return { accepted, rejected, roomFull: vehicles.length > free };
  }

  countOthersVehicles(sceneryKey, playerId) {
    return this.getRoomPlayers(sceneryKey, playerId).reduce((sum, session) => sum + session.consist.length, 0);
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

  // One player of a room sends the map at a time, so that the parts of many unfinished ones don't fill the memory. Another
  // takes over when the first hasn't finished in time.
  addTrackMapChunk(sceneryKey, playerId, { chunk, total, segments }, now = monotonicNow()) {
    if (!this.rooms.has(sceneryKey) || this.trackMaps.has(sceneryKey)) return;
    let upload = this.trackMapUploads.get(sceneryKey);
    if (upload && upload.playerId !== playerId && now - upload.startedAt < TRACK_MAP_UPLOAD_MS) return;
    if (upload?.playerId !== playerId || upload.chunks.length !== total) {
      upload = { playerId, startedAt: now, chunks: new Array(total).fill(null) };
      this.trackMapUploads.set(sceneryKey, upload);
    }
    upload.chunks[chunk] = segments;
    if (upload.chunks.includes(null)) return;
    this.trackMapUploads.delete(sceneryKey);
    this.setTrackMap(sceneryKey, upload.chunks.flat());
  }

  setTrackMap(sceneryKey, segments) {
    if (!this.rooms.has(sceneryKey) || this.trackMaps.has(sceneryKey)) return;
    if (!Array.isArray(segments)) return;
    this.trackMaps.set(sceneryKey, segments.slice(0, MAX_TRACK_MAP_SEGMENTS));
  }

  getTrackMap(sceneryKey) {
    return this.trackMaps.get(sceneryKey) ?? null;
  }

  appendChat(sceneryKey, entry) {
    const log = this.chatLogs.get(sceneryKey);
    if (!log) return;
    log.push(entry);
    if (log.length > MAX_CHAT_LOG) {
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

  broadcast(sceneryKey, payload, excludePlayerId = null) {
    const room = this.rooms.get(sceneryKey);
    if (!room) return;
    const raw = JSON.stringify(payload);
    for (const [id, session] of room.entries()) {
      if (id === excludePlayerId || session.kicked) continue;
      sendBounded(session.ws, raw);
    }
  }

  // The state of a player's train, to the others of the room. The text is made into bytes once for all of them.
  broadcastState(sender, payload) {
    const turn = sender.statesSent;
    sender.statesSent += 1;
    const receivers = this.getRoomPlayers(sender.sceneryKey, sender.id).filter((other) => getsState(other, sender, turn));
    if (receivers.length === 0) return;
    const raw = Buffer.from(JSON.stringify(payload));
    for (const { ws } of receivers) {
      ws.holdWrites?.();
      sendBounded(ws, raw, true);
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

  // The code is one of REASONS; an administrator may give a text of their own with it.
  kickPlayer(playerId, code, reason = REASONS[code]) {
    const session = this.players.get(playerId);
    if (!session) return false;

    session.kicked = true;
    const wasDispatcher = session.role === 'dispatcher';
    try {
      if (session.ws.readyState === 1) {
        session.ws.send(JSON.stringify({ type: 'kicked', code, reason }));
      }
      session.ws.close(4003, truncateUtf8(reason, 120)); // a close frame holds 123 bytes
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
    for (const [scenery, room] of this.rooms) {
      if (room.size === 0) continue;
      rooms.push({
        scenery,
        playerCount: room.size,
        dispatcherCount: this.getDispatcherCount(scenery),
        hasTrackMap: this.hasTrackMap(scenery),
        players: [...room.values()].map(describePlayer),
        chatLog: this.chatLogs.get(scenery) ?? [],
      });
    }
    return { totalPlayers: this.players.size, totalRooms: rooms.length, rooms };
  }
}
