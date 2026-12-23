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

// Connections, before and after the login.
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
export const MAX_UNAUTH_CONNECTIONS = 64;
export const MAX_UNAUTH_CONNECTIONS_PER_ADDRESS = 8;
export const AUTH_TIMEOUT_MS = 10000;
export const HEARTBEAT_MS = 15000;
export const CLOSE_TIMEOUT_MS = 2000;

// Messages. The windows of all messages are 5 s long, so that what a short stall of the network held back passes.
export const MAX_MESSAGE_BYTES = 256 * 1024;
export const MAX_AUTH_MESSAGE_BYTES = 4 * 1024;
export const MAX_FRAGMENTS = 256;
export const ALL_MESSAGES = { limit: 400, windowMs: 5000 };
export const ALL_BYTES = { limit: 24 * 1024 * 1024, windowMs: 5000 };
export const TYPE_RATE_LIMITS = new Map([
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
export const CONSISTS_PER_MINUTE = 20;
// Vehicles of a kind the account hasn't shown yet: every other client loads them and keeps them until the scenario ends.
export const NEW_VEHICLES = { limit: 256, windowMs: 10 * 60 * 1000 };

// What waits to be sent to a slow receiver: above the first states are left out, above the second it is disconnected.
export const HIGH_WATERMARK_BYTES = 2 * 1024 * 1024;
export const CRITICAL_WATERMARK_BYTES = 8 * 1024 * 1024;

// Logins, of the players and of the panel.
export const LOGIN_LIMITS = {
  attemptsPerAddress: { limit: 10, windowMs: 60 * 1000 },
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
  slack: 100, // m
  lagMs: 15000, // how long a silence of the network is made up for
  couplerGap: 15, // m between the ends of two vehicles of one train
  unknownLength: 60, // m, of a vehicle whose length wasn't given
  // a jump is refused this long, then taken as a new place (the player moved the train, or a debugging function did)
  holdMs: 2000,
  jumps: { limit: 3, windowMs: 5 * 60 * 1000 },
  blockMs: 5 * 60 * 1000, // how long the account can't log in after being disconnected for more jumps than that
};
export const RADIO_RANGE_FROM_TRAIN = 200; // m between the sender of a radio message and its train
