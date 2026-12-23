/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import { AccountStore } from './accounts.js';
import { AdminStore } from './admins.js';
import { tlsFromEnvironment } from './net.js';
import { RoomManager } from './rooms.js';
import { createWsServer } from './wsServer.js';
import { createAdminServer } from './adminServer.js';
import { logSafe } from './text.js';

const WS_PORT = Number(process.env.WS_PORT || 42400);
const WS_HOST = process.env.WS_HOST || '127.0.0.1';
const ADMIN_PORT = Number(process.env.ADMIN_PORT || 5000);
const ADMIN_HOST = process.env.ADMIN_HOST || '127.0.0.1';
const TRUST_PROXY = process.env.TRUST_PROXY === '1';

// What the owner has to set right is said in one line, without the place in the code.
function stop(err) {
  console.error(logSafe(err.message, 2000));
  process.exit(1);
}

let tlsOptions = null;
try {
  tlsOptions = tlsFromEnvironment(process.env, [WS_HOST, ADMIN_HOST]);
} catch (err) {
  stop(err);
}
if (process.getuid?.() === 0) {
  console.warn('[srv] Running as root. Use an account of its own without other rights.');
}

const startedAt = Date.now();
const accounts = new AccountStore();
const admins = new AdminStore();
await admins.ensureInitialAdmin().catch(stop);
const rooms = new RoomManager();

const wss = createWsServer({
  port: WS_PORT,
  host: WS_HOST,
  tlsOptions,
  trustProxy: TRUST_PROXY,
  accounts,
  rooms,
  playerCollisions: process.env.PLAYER_COLLISIONS === '1',
});

const adminServer = createAdminServer({
  port: ADMIN_PORT,
  host: ADMIN_HOST,
  tlsOptions,
  trustProxy: TRUST_PROXY,
  wsPort: WS_PORT,
  accounts,
  admins,
  rooms,
  startedAt,
});

function shutdown(signal, exitCode = 0) {
  console.log(`\n[srv] Received ${signal}, shutting down...`);
  process.exitCode = exitCode;
  wss.close(() => {
    adminServer.close(() => {
      process.exit(exitCode);
    });
  });
  setTimeout(() => process.exit(exitCode), 2000).unref();
}

process.on('SIGINT', () => shutdown('SIGINT'));
process.on('SIGTERM', () => shutdown('SIGTERM'));

// A promise nobody waited for failed: what it was for is lost, the players connected aren't.
process.on('unhandledRejection', (reason) => {
  console.error('[srv] Unhandled rejection:', logSafe(reason?.stack ?? reason, 2000));
});
// The state can't be trusted any more. The accounts are on the disk; what started the server starts it again.
process.on('uncaughtException', (err) => {
  console.error('[srv] Uncaught exception, stopping:', logSafe(err?.stack ?? err, 2000));
  shutdown('an uncaught exception', 1);
});
