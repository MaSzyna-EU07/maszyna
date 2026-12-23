/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import { MAX_COORDINATE, MAX_SPEED_KMH, MAX_VEHICLES_PER_CONSIST, MAX_PASSWORD } from './limits.js';
import { cleanChat, cleanText, hasUnsafeChars } from './text.js';

const MAX_TRACK_MAP_CHUNKS = 40;
const MAX_SEGMENTS_PER_CHUNK = 2000;

// Names Windows opens as a device whatever folder they are in, with an extension or without.
const DEVICE_NAME = /^(?:CON|PRN|AUX|NUL|CONIN\$|CONOUT\$|(?:COM|LPT)[0-9¹²³]) *(?:\.|$)/i;

// Windows drops dots and spaces at the end of a name, so ".. " would be ".." there; "." and ".." end with a dot too.
function isSafePathSegment(segment) {
  return segment !== '' && !/[. ]$/.test(segment) && !DEVICE_NAME.test(segment);
}

// The names of vehicles, skins and sounds that the players' games turn into paths of files.
export function isSafeRelativePath(p) {
  if (typeof p !== 'string' || p.length === 0 || Buffer.byteLength(p) > 256 || !p.isWellFormed()) return false;
  if (/[<>:"|?*]/.test(p) || hasUnsafeChars(p)) return false;
  return p.split(/[/\\]/).every(isSafePathSegment);
}

const MAX_LIGHT_INDEX = 7;
const MAX_WAY = 7; // of a switch; a crossing gives negative ones

function finiteNumber(val, fallback = 0, min = -1e9, max = 1e9) {
  if (typeof val !== 'number' || !Number.isFinite(val)) return fallback;
  return Math.min(max, Math.max(min, val));
}

// The digits nobody can see are left off: every state goes to all the others in the room, twenty times a second.
function round(value, decimals) {
  const scale = 10 ** decimals;
  return Math.round(value * scale) / scale;
}

// Three numbers from -max to max; NaN and the infinities fail the comparison.
function boundedVec3(arr, max, decimals) {
  if (!Array.isArray(arr) || arr.length !== 3) return null;
  return arr.every((n) => typeof n === 'number' && Math.abs(n) <= max) ? arr.map((n) => round(n, decimals)) : null;
}

// To a millimetre.
function position(arr) {
  return boundedVec3(arr, MAX_COORDINATE, 3);
}

// An axis of a vehicle: a unit vector, give or take the rounding.
function axis(arr) {
  return boundedVec3(arr, 1.5, 6);
}

// The track may have no name: the client then looks for it near the vehicle.
function sanitizeAxle(axle) {
  if (!axle || typeof axle !== 'object' || Array.isArray(axle)) return null;
  const { track, path: way, dist, dir } = axle;
  if (typeof track !== 'string' || track.length > 256 || cleanText(track) !== track) return null;
  if (!Number.isInteger(way) || Math.abs(way) > MAX_WAY) return null;
  if (typeof dist !== 'number' || !Number.isFinite(dist) || dist < 0 || dist > 100000) return null;
  if (dir !== -1 && dir !== 1) return null;
  return { track, path: way, dist: round(dist, 3), dir };
}

// The two axles of a vehicle, front (Axle0) first; null when the field is missing or malformed.
export function sanitizeAxles(axles) {
  if (!Array.isArray(axles) || axles.length !== 2) return null;
  const front = sanitizeAxle(axles[0]);
  const rear = sanitizeAxle(axles[1]);
  if (!front || !rear) return null;
  return [front, rear];
}

export function sanitizeConsist(vehicles) {
  if (!Array.isArray(vehicles)) return null;
  const out = [];
  for (const v of vehicles.slice(0, MAX_VEHICLES_PER_CONSIST)) {
    if (!v || typeof v !== 'object') continue;
    const { basedir, typename, skin } = v;
    if (!isSafeRelativePath(basedir) || !isSafeRelativePath(typename)) continue;
    out.push({
      name: cleanText(v.name),
      basedir,
      skin: isSafeRelativePath(skin) ? skin : '',
      typename,
      reversed: Boolean(v.reversed),
      length: finiteNumber(v.length, 0, 0, 200),
    });
  }
  return out;
}

const STATE_FLAGS = [
  'pant_front', 'pant_rear', 'high_beam', 'dim_headlights', 'headlights_a_off', 'headlights_b_off', 'compartment_lights',
  'door_left_opening', 'door_left_closing', 'door_right_opening', 'door_right_closing', 'door_locked', 'converter', 'compressor',
  'pant_comp', 'br_vent',
];
// name, smallest, largest, decimals
const STATE_NUMBERS = [
  ['vel', -MAX_SPEED_KMH, MAX_SPEED_KMH, 3],
  ['lights_front', 0, 65535, 0],
  ['lights_rear', 0, 65535, 0],
  ['cab_active', -2, 2, 0],
  ['interior_light', 0, 10, 3],
  ['door_left', 0, 1000, 3],
  ['door_right', 0, 1000, 3],
  ['horn', 0, 10, 0],
];

// A flag that is off, a number that is 0 and a track without a name are left out: that is what the client takes when they
// are missing, and they are most of a state.
function sanitizeVehicleState(v) {
  if (!v || typeof v !== 'object') return null;
  const pos = position(v.pos);
  const front = axis(v.front);
  const up = axis(v.up);
  const left = axis(v.left);
  if (!pos || !front || !up || !left) return null;
  const entry = { name: cleanText(v.name), pos, front, up, left, vel: 0 };
  const track = cleanText(v.track);
  if (track) entry.track = track;
  for (const name of STATE_FLAGS) {
    if (v[name]) entry[name] = true;
  }
  for (const [name, min, max, decimals] of STATE_NUMBERS) {
    const value = finiteNumber(v[name], 0, min, max);
    const kept = decimals === 0 ? Math.trunc(value) : round(value, decimals);
    if (kept !== 0) entry[name] = kept;
  }
  const axles = sanitizeAxles(v.axles);
  if (axles) entry.axles = axles;
  return entry;
}

export function sanitizeState(vehicles) {
  if (!Array.isArray(vehicles)) return null;
  return vehicles
    .slice(0, MAX_VEHICLES_PER_CONSIST)
    .map(sanitizeVehicleState)
    .filter((entry) => entry !== null);
}

function sanitizeSegments(segments) {
  if (!Array.isArray(segments)) return null;
  return segments
    .slice(0, MAX_SEGMENTS_PER_CHUNK)
    .filter((s) => Array.isArray(s) && s.length === 4 && s.every((n) => typeof n === 'number' && Math.abs(n) <= MAX_COORDINATE));
}

// The name of an event or a model of the scenery, as the dispatcher sends it.
function isSceneryName(name) {
  return typeof name === 'string' && name !== '' && cleanText(name) === name;
}

function radioChannel(msg) {
  return Math.trunc(finiteNumber(msg.channel, 1, 0, 99));
}

// The messages of each type with only the fields it has, or null when one of them is wrong.
const VALIDATORS = new Map(
  Object.entries({
    ping: (msg) => ({ t: finiteNumber(msg.t, Date.now(), 0, 1e15) }),

    auth({ login, password, scenery, last_seq: lastSeq }) {
      if (typeof login !== 'string' || typeof password !== 'string' || typeof scenery !== 'string') return null;
      if (login.length > 128 || password.length > MAX_PASSWORD || scenery.length > 1024) return null;
      return {
        login: login.trim().normalize('NFC'),
        password,
        scenery,
        lastSeq: Number.isSafeInteger(lastSeq) && lastSeq >= 0 ? lastSeq : 0,
      };
    },

    consist(msg) {
      const vehicles = sanitizeConsist(msg.vehicles);
      return vehicles && { vehicles };
    },

    state(msg) {
      const vehicles = sanitizeState(msg.vehicles);
      return vehicles && { t: finiteNumber(msg.t, Date.now(), 0, 1e15), vehicles };
    },

    chat: (msg) => (typeof msg.text === 'string' ? { text: cleanChat(msg.text) } : null),

    track_map_chunk(msg) {
      const segments = sanitizeSegments(msg.segments);
      if (!segments) return null;
      const total = Math.trunc(finiteNumber(msg.total, 1, 1, MAX_TRACK_MAP_CHUNKS));
      const chunk = Math.trunc(finiteNumber(msg.chunk, 0, 0, total - 1));
      return { chunk, total, segments };
    },

    // '%' would make the client's queueevent read the rest of the name as the activating vehicle
    dispatcher_event: ({ event }) => (isSceneryName(event) && !event.includes('%') ? { event } : null),

    dispatcher_light({ model, index, level }) {
      // the lights of a model are lsLights[0..7] (iMaxNumLights) on the client
      if (!isSceneryName(model) || !Number.isInteger(index) || index < 0 || index > MAX_LIGHT_INDEX) return null;
      return { model, index, level: finiteNumber(level, 0, 0, 10) };
    },

    radio_call(msg) {
      const pos = position(msg.pos);
      return pos && { call: Math.trunc(finiteNumber(msg.call, 3, 0, 10)), channel: radioChannel(msg), pos };
    },

    radio_stop(msg) {
      const pos = position(msg.pos);
      return pos && { channel: radioChannel(msg), pos };
    },

    radio_msg(msg) {
      const pos = position(msg.pos);
      if (!pos || !isSafeRelativePath(msg.sound)) return null;
      return { channel: radioChannel(msg), sound: msg.sound, pos };
    },
  })
);

export function validateClientMessage(raw) {
  let msg;
  try {
    msg = JSON.parse(typeof raw === 'string' ? raw : raw.toString('utf8'));
  } catch {
    return null;
  }
  if (!msg || typeof msg !== 'object' || Array.isArray(msg)) return null;
  const fields = VALIDATORS.get(msg.type)?.(msg);
  return fields ? { type: msg.type, ...fields } : null;
}
