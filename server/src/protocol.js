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
const DEVICE_NAME = /^(?:CON|PRN|AUX|NUL|CONIN\$|CONOUT\$|(?:COM|LPT)[0-9¹²³])[ ]*(?:\.|$)/i;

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

function finiteNumber(val, fallback = 0, min = -1e9, max = 1e9) {
  if (typeof val !== 'number' || !Number.isFinite(val)) return fallback;
  return Math.min(max, Math.max(min, val));
}

// Three numbers from -max to max; NaN and the infinities fail the comparison.
function boundedVec3(arr, max) {
  if (!Array.isArray(arr) || arr.length !== 3) return null;
  return arr.every((n) => typeof n === 'number' && Math.abs(n) <= max) ? [...arr] : null;
}

function position(arr) {
  return boundedVec3(arr, MAX_COORDINATE);
}

// An axis of a vehicle: a unit vector, give or take the rounding.
function axis(arr) {
  return boundedVec3(arr, 1.5);
}

function sanitizeAxle(axle) {
  if (!axle || typeof axle !== 'object' || Array.isArray(axle)) return null;
  const { track, path: way, dist, dir } = axle;
  if (typeof track !== 'string' || track.length > 256 || cleanText(track) !== track) return null;
  if (!Number.isInteger(way) || way < 0 || way > 7) return null;
  if (typeof dist !== 'number' || !Number.isFinite(dist) || dist < 0 || dist > 100000) return null;
  if (dir !== -1 && dir !== 1) return null;
  return { track, path: way, dist, dir };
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

export function sanitizeState(vehicles) {
  if (!Array.isArray(vehicles)) return null;
  const out = [];
  for (const v of vehicles.slice(0, MAX_VEHICLES_PER_CONSIST)) {
    if (!v || typeof v !== 'object') continue;
    const pos = position(v.pos);
    const front = axis(v.front);
    const up = axis(v.up);
    const left = axis(v.left);
    if (!pos || !front || !up || !left) continue;
    const entry = {
      name: cleanText(v.name),
      track: cleanText(v.track),
      pos,
      front,
      up,
      left,
      vel: finiteNumber(v.vel, 0, -MAX_SPEED_KMH, MAX_SPEED_KMH),
      pant_front: Boolean(v.pant_front),
      pant_rear: Boolean(v.pant_rear),
      lights_front: Math.trunc(finiteNumber(v.lights_front, 0, 0, 65535)),
      lights_rear: Math.trunc(finiteNumber(v.lights_rear, 0, 0, 65535)),
      high_beam: Boolean(v.high_beam),
      dim_headlights: Boolean(v.dim_headlights),
      headlights_a_off: Boolean(v.headlights_a_off),
      headlights_b_off: Boolean(v.headlights_b_off),
      cab_active: Math.trunc(finiteNumber(v.cab_active, 0, -2, 2)),
      interior_light: finiteNumber(v.interior_light, 0, 0, 10),
      compartment_lights: Boolean(v.compartment_lights),
      door_left: finiteNumber(v.door_left, 0, 0, 1000),
      door_right: finiteNumber(v.door_right, 0, 0, 1000),
      door_left_opening: Boolean(v.door_left_opening),
      door_left_closing: Boolean(v.door_left_closing),
      door_right_opening: Boolean(v.door_right_opening),
      door_right_closing: Boolean(v.door_right_closing),
      door_locked: Boolean(v.door_locked),
      horn: Math.trunc(finiteNumber(v.horn, 0, 0, 10)),
      converter: Boolean(v.converter),
      compressor: Boolean(v.compressor),
      pant_comp: Boolean(v.pant_comp),
      br_vent: Boolean(v.br_vent),
    };
    const axles = sanitizeAxles(v.axles);
    if (axles) entry.axles = axles;
    out.push(entry);
  }
  return out;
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

export function validateClientMessage(raw) {
  let msg;
  try {
    msg = JSON.parse(typeof raw === 'string' ? raw : raw.toString('utf8'));
  } catch {
    return null;
  }
  if (!msg || typeof msg !== 'object' || Array.isArray(msg) || typeof msg.type !== 'string') {
    return null;
  }
  switch (msg.type) {
    case 'ping':
      return { type: 'ping', t: finiteNumber(msg.t, Date.now(), 0, 1e15) };
    case 'auth':
      if (typeof msg.login !== 'string' || typeof msg.password !== 'string' || typeof msg.scenery !== 'string') {
        return null;
      }
      if (msg.login.length > 128 || msg.password.length > MAX_PASSWORD || msg.scenery.length > 1024) return null;
      return {
        type: 'auth',
        login: msg.login.trim().normalize('NFC'),
        password: msg.password,
        scenery: msg.scenery,
        lastSeq: Number.isSafeInteger(msg.last_seq) && msg.last_seq >= 0 ? msg.last_seq : 0,
      };
    case 'consist': {
      const vehicles = sanitizeConsist(msg.vehicles);
      if (!vehicles) return null;
      return { type: 'consist', vehicles };
    }
    case 'state': {
      const vehicles = sanitizeState(msg.vehicles);
      if (!vehicles) return null;
      return { type: 'state', t: finiteNumber(msg.t, Date.now(), 0, 1e15), vehicles };
    }
    case 'chat':
      if (typeof msg.text !== 'string') return null;
      return { type: 'chat', text: cleanChat(msg.text) };
    case 'track_map_chunk': {
      const segments = sanitizeSegments(msg.segments);
      if (!segments) return null;
      const total = Math.trunc(finiteNumber(msg.total, 1, 1, MAX_TRACK_MAP_CHUNKS));
      const chunk = Math.trunc(finiteNumber(msg.chunk, 0, 0, total - 1));
      return { type: 'track_map_chunk', chunk, total, segments };
    }
    case 'dispatcher_event':
      // '%' would make the client's queueevent read the rest of the name as the activating vehicle
      if (!isSceneryName(msg.event) || msg.event.includes('%')) return null;
      return { type: 'dispatcher_event', event: msg.event };
    case 'dispatcher_light':
      if (!isSceneryName(msg.model)) return null;
      // the lights of a model are lsLights[0..7] (iMaxNumLights) on the client
      if (!Number.isInteger(msg.index) || msg.index < 0 || msg.index > MAX_LIGHT_INDEX) return null;
      return {
        type: 'dispatcher_light',
        model: msg.model,
        index: msg.index,
        level: finiteNumber(msg.level, 0, 0, 10),
      };
    case 'radio_call': {
      const pos = position(msg.pos);
      if (!pos) return null;
      return {
        type: 'radio_call',
        call: Math.trunc(finiteNumber(msg.call, 3, 0, 10)),
        channel: Math.trunc(finiteNumber(msg.channel, 1, 0, 99)),
        pos,
      };
    }
    case 'radio_stop': {
      const pos = position(msg.pos);
      if (!pos) return null;
      return {
        type: 'radio_stop',
        channel: Math.trunc(finiteNumber(msg.channel, 1, 0, 99)),
        pos,
      };
    }
    case 'radio_msg': {
      const pos = position(msg.pos);
      if (!pos || !isSafeRelativePath(msg.sound)) return null;
      return {
        type: 'radio_msg',
        channel: Math.trunc(finiteNumber(msg.channel, 1, 0, 99)),
        sound: msg.sound,
        pos,
      };
    }
    default:
      return null;
  }
}
