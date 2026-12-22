export function isSafeRelativePath(p) {
  if (typeof p !== 'string' || p.length === 0 || p.length > 256) return false;
  if (p.startsWith('/') || p.startsWith('\\')) return false;
  if (/^[a-zA-Z]:/.test(p)) return false;
  if (/[\x00-\x1f<>:"|?*]/.test(p)) return false;
  const segments = p.split(/[/\\]/);
  for (const seg of segments) {
    if (!seg || seg === '.' || seg === '..') return false;
  }
  return true;
}

function finiteNumber(val, fallback = 0, min = -1e9, max = 1e9) {
  if (typeof val !== 'number' || !Number.isFinite(val)) return fallback;
  return Math.min(max, Math.max(min, val));
}

function finiteVec3(arr) {
  if (!Array.isArray(arr) || arr.length !== 3) return null;
  const x = arr[0];
  const y = arr[1];
  const z = arr[2];
  if (
    typeof x !== 'number' || !Number.isFinite(x) ||
    typeof y !== 'number' || !Number.isFinite(y) ||
    typeof z !== 'number' || !Number.isFinite(z)
  ) {
    return null;
  }
  return [x, y, z];
}

function cleanString(val, maxLen = 256) {
  if (typeof val !== 'string') return '';
  return val.slice(0, maxLen);
}

export function sanitizeConsist(vehicles) {
  if (!Array.isArray(vehicles)) return null;
  const out = [];
  for (const v of vehicles.slice(0, 64)) {
    if (!v || typeof v !== 'object') continue;
    const basedir = cleanString(v.basedir, 256);
    const typename = cleanString(v.typename, 256);
    if (!isSafeRelativePath(basedir) || !isSafeRelativePath(typename)) continue;
    const skin = cleanString(v.skin, 256);
    out.push({
      name: cleanString(v.name, 256),
      basedir,
      skin: skin && isSafeRelativePath(skin) ? skin : '',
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
  for (const v of vehicles.slice(0, 64)) {
    if (!v || typeof v !== 'object') continue;
    const pos = finiteVec3(v.pos);
    const front = finiteVec3(v.front);
    const up = finiteVec3(v.up);
    const left = finiteVec3(v.left);
    if (!pos || !front || !up || !left) continue;
    out.push({
      name: cleanString(v.name, 256),
      pos,
      front,
      up,
      left,
      vel: finiteNumber(v.vel, 0, -500, 500),
      pant_front: Boolean(v.pant_front),
      pant_rear: Boolean(v.pant_rear),
      lights_front: Math.trunc(finiteNumber(v.lights_front, 0, 0, 255)),
      lights_rear: Math.trunc(finiteNumber(v.lights_rear, 0, 0, 255)),
      high_beam: Boolean(v.high_beam),
      dim_headlights: Boolean(v.dim_headlights),
      headlights_a_off: Boolean(v.headlights_a_off),
      headlights_b_off: Boolean(v.headlights_b_off),
      cab_active: Math.trunc(finiteNumber(v.cab_active, 0, -2, 2)),
      interior_light: finiteNumber(v.interior_light, 0, 0, 10),
      compartment_lights: Boolean(v.compartment_lights),
      door_left: finiteNumber(v.door_left, 0, 0, 1),
      door_right: finiteNumber(v.door_right, 0, 0, 1),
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
    });
  }
  return out;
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
      return {
        type: 'auth',
        login: msg.login.trim().slice(0, 64),
        password: msg.password.slice(0, 256),
        scenery: msg.scenery.slice(0, 256),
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
      return { type: 'chat', text: msg.text.replace(/[\r\n]+/g, ' ').trim().slice(0, 300) };
    case 'track_map':
      if (!Array.isArray(msg.segments)) return null;
      return {
        type: 'track_map',
        segments: msg.segments
          .slice(0, 50000)
          .filter((s) => Array.isArray(s) && s.length === 4 && s.every((n) => typeof n === 'number' && Number.isFinite(n))),
      };
    case 'dispatcher_event':
      if (typeof msg.event !== 'string' || !msg.event || msg.event.length > 256) return null;
      return { type: 'dispatcher_event', event: msg.event };
    case 'dispatcher_light':
      if (typeof msg.model !== 'string' || !msg.model || msg.model.length > 256) return null;
      return {
        type: 'dispatcher_light',
        model: msg.model,
        index: Math.trunc(finiteNumber(msg.index, 0, -100, 1000)),
        level: finiteNumber(msg.level, 0, 0, 10),
      };
    case 'radio_call': {
      const pos = finiteVec3(msg.pos);
      if (!pos) return null;
      return {
        type: 'radio_call',
        call: Math.trunc(finiteNumber(msg.call, 3, 0, 10)),
        channel: Math.trunc(finiteNumber(msg.channel, 1, 0, 99)),
        pos,
      };
    }
    case 'radio_stop': {
      const pos = finiteVec3(msg.pos);
      if (!pos) return null;
      return {
        type: 'radio_stop',
        channel: Math.trunc(finiteNumber(msg.channel, 1, 0, 99)),
        pos,
      };
    }
    case 'radio_msg': {
      const pos = finiteVec3(msg.pos);
      if (!pos || typeof msg.sound !== 'string' || !isSafeRelativePath(msg.sound)) return null;
      return {
        type: 'radio_msg',
        channel: Math.trunc(finiteNumber(msg.channel, 1, 0, 99)),
        sound: msg.sound,
        pos,
      };
    }
    case 'asset_get':
      if (typeof msg.path !== 'string' || !isSafeRelativePath(msg.path)) return null;
      return { type: 'asset_get', path: msg.path };
    case 'asset_upload':
      if (
        typeof msg.path !== 'string' ||
        !isSafeRelativePath(msg.path) ||
        typeof msg.data !== 'string' ||
        msg.data.length > 350000
      ) {
        return null;
      }
      return {
        type: 'asset_upload',
        requestId: cleanString(msg.requestId, 128),
        path: msg.path,
        chunk: Math.trunc(finiteNumber(msg.chunk, 0, 0, 255)),
        total: Math.trunc(finiteNumber(msg.total, 1, 1, 256)),
        data: msg.data,
      };
    default:
      return null;
  }
}
