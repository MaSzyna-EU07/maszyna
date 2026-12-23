/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Every limit the server enforces, in one place. The reasons are in docs/multiplayer-architecture.md, "Security model".

export const MAX_ROOMS = 50;
export const MAX_PLAYERS_PER_ROOM = 64;
export const MAX_TOTAL_PLAYERS = 256;
export const MAX_VEHICLES_PER_CONSIST = 64;
export const MAX_VEHICLES_PER_ROOM = 1024;
export const MAX_CHAT_LOG = 100;
export const MAX_TRACK_MAP_SEGMENTS = 50000;
export const MAX_LIGHT_MODELS_PER_ROOM = 1000;
export const MAX_DISPATCHER_EVENT_LOG = 4096;

// How long a room without players is kept: a line that dropped at the server's end drops all of them, and what the dispatchers
// set has to be there when they come back.
export const ROOM_KEEP_MS = 30 * 1000;

// Connections, before and after the login. A school or a dormitory is one address, and after a restart of the server all of its
// players come back at once.
export const SOCKETS = {
  game: { total: 1024, perAddress: 64 },
  panel: { total: 128, perAddress: 32 },
};
export const HTTP_TIMEOUTS = {
  tlsHandshakeMs: 10000,
  headersMs: 10000,
  requestMs: 15000,
  keepAliveMs: 5000,
  checkEveryMs: 2000,
};
export const MAX_HEADER_BYTES = 8 * 1024;
export const MAX_UNAUTH_CONNECTIONS = 256;
export const MAX_UNAUTH_CONNECTIONS_PER_ADDRESS = 16;
export const AUTH_TIMEOUT_MS = 10000;
// A connection that answers none of so many pings in a row is ended, so after 30 to 45 s of silence. A line out for 13 s can stay
// silent for 26 s, as TCP waits longer before each next try.
export const HEARTBEAT_MS = 15000;
export const MAX_MISSED_PONGS = 2;
export const CLOSE_TIMEOUT_MS = 2000;

// Messages: so many at once, then so many a second. What a stall of the network held back comes at once: up to 45 s of 20 states
// a second, but no more than the 16 MiB a client keeps and what the system buffers.
export const MAX_MESSAGE_BYTES = 256 * 1024;
export const MAX_AUTH_MESSAGE_BYTES = 4 * 1024;
export const MAX_FRAGMENTS = 256;
export const ALL_MESSAGES = { burst: 1200, perSecond: 80 };
export const ALL_BYTES = { burst: 32 * 1024 * 1024, perSecond: 5 * 1024 * 1024 };
export const TYPE_RATE_LIMITS = new Map([
  ['state', { burst: 30, perSecond: 30 }],
  ['chat', { burst: 5, perSecond: 5 }],
  ['consist', { burst: 2, perSecond: 2 }],
  ['radio_call', { burst: 5, perSecond: 5 }],
  ['radio_stop', { burst: 5, perSecond: 5 }],
  ['radio_msg', { burst: 5, perSecond: 5 }],
  // a change refused would leave the dispatcher's own switches other than everybody else's
  ['dispatcher_event', { burst: 100, perSecond: 20 }],
  ['dispatcher_light', { burst: 100, perSecond: 20 }],
  ['track_map_chunk', { burst: 60, perSecond: 60 }],
]);
// Beside the budget of the second: shunting changes the consist often, but not for long.
export const CONSISTS = { burst: 20, perSecond: 1 / 3 };
// Vehicles of a kind the account hasn't shown yet: every other client loads them and keeps them until the scenario ends. A
// consist over this waits.
export const NEW_VEHICLES = { burst: 256, perSecond: 256 / (10 * 60) };

// The states that go to a player: all of those near its train, of the trains further away only every so many (5 a second, which
// the client still draws smoothly), and few while its scenery loads, as the game doesn't read them then.
export const FAR_STATES = { distance: 3000, every: 4 };
export const LOADING_STATES = { every: 20 };

// The states for a player are written together every so often: in a full room most of the work is in the writing.
export const WRITE_EVERY_MS = 10;

// What waits to be sent to a slow receiver: above the first states are left out, as they would come too late to be of use, above
// the second it is disconnected.
export const HIGH_WATERMARK_BYTES = 512 * 1024;
export const CRITICAL_WATERMARK_BYTES = 8 * 1024 * 1024;

// Logins, of the players and of the panel. The attempts are those that failed or haven't ended yet.
export const LOGIN_LIMITS = {
  attemptsPerAddress: { limit: 30, windowMs: 60 * 1000 },
  failsPerAccountAndAddress: { limit: 5, windowMs: 60 * 1000 },
  // over this, only addresses the account logged in from before may try
  failsPerAccount: { limit: 50, windowMs: 10 * 60 * 1000 },
};
export const PANEL_LOGIN_LIMITS = {
  attemptsPerAddress: { limit: 10, windowMs: 5 * 60 * 1000 },
  failsPerAccountAndAddress: { limit: 5, windowMs: 5 * 60 * 1000 },
  failsPerAccount: { limit: 30, windowMs: 30 * 60 * 1000 },
};
// scrypt takes about 16 MiB and tens of ms of a thread each
export const MAX_CONCURRENT_HASHES = 4;
export const MAX_WAITING_HASHES = 64;
export const MIN_PLAYER_PASSWORD = 8;
export const MIN_ADMIN_PASSWORD = 12;
export const MAX_PASSWORD = 256;

export const PANEL_SESSION_MS = 12 * 60 * 60 * 1000;
export const PANEL_IDLE_MS = 60 * 60 * 1000;
export const MAX_PANEL_SESSIONS = 50;
export const MAX_PANEL_BODY_BYTES = 16 * 1024;

// Movement: a train may go as far as its reported speed takes it in the time that passed on the server, and a bit more.
export const MAX_COORDINATE = 1e6; // m from the origin of the scenery
export const MAX_SPEED_KMH = 500;
export const MOVEMENT = {
  speedFactor: 1.3,
  extraSpeed: 3, // m/s
  acceleration: 1.5, // m/s2, of a train that may have started or sped up during a silence of the network
  slack: 100, // m
  lagMs: HEARTBEAT_MS * (MAX_MISSED_PONGS + 1), // how long a silence is made up for: the longest a connection lives through
  couplerGap: 15, // m between the ends of two vehicles of one train
  unknownLength: 60, // m, of a vehicle whose length wasn't given
  // a jump is refused this long, then taken as a new place (the player moved the train, or a debugging function did)
  holdMs: 2000,
  jumps: { limit: 3, windowMs: 5 * 60 * 1000 },
  blockMs: 5 * 60 * 1000, // how long the account can't log in after being disconnected for more jumps than that
};
export const RADIO_RANGE_FROM_TRAIN = 200; // m between the sender of a radio message and its train
