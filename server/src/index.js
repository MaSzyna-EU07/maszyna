import fs from 'node:fs';
import { AccountStore } from './accounts.js';
import { AdminStore } from './admins.js';
import { RoomManager } from './rooms.js';
import { createWsServer } from './wsServer.js';
import { createAdminServer } from './adminServer.js';

const WS_PORT = Number(process.env.WS_PORT || 42400);
const WS_HOST = process.env.WS_HOST || '127.0.0.1';
const ADMIN_PORT = Number(process.env.ADMIN_PORT || 5000);
const ADMIN_HOST = process.env.ADMIN_HOST || '127.0.0.1';
const ALLOW_INSECURE_BIND = process.env.ALLOW_INSECURE_BIND === '1';

function isLoopbackHost(h) {
  return h === '127.0.0.1' || h === '::1' || h === 'localhost';
}

let tlsOptions = null;
if (process.env.TLS_CERT && process.env.TLS_KEY) {
  tlsOptions = {
    cert: fs.readFileSync(process.env.TLS_CERT),
    key: fs.readFileSync(process.env.TLS_KEY),
  };
} else {
  if ((!isLoopbackHost(WS_HOST) || !isLoopbackHost(ADMIN_HOST)) && !ALLOW_INSECURE_BIND) {
    throw new Error(
      '[srv] Refusing to bind outside 127.0.0.1/::1 without TLS_CERT & TLS_KEY (set ALLOW_INSECURE_BIND=1 only behind a trusted TLS proxy).'
    );
  }
  console.warn('[srv] TLS_CERT / TLS_KEY not set — listening on loopback only.');
}

const startedAt = Date.now();
const accounts = new AccountStore();
const admins = new AdminStore();
await admins.ensureInitialAdmin();
const rooms = new RoomManager();

const wss = createWsServer({
  port: WS_PORT,
  host: WS_HOST,
  tlsOptions,
  accounts,
  rooms,
});

const adminServer = createAdminServer({
  port: ADMIN_PORT,
  host: ADMIN_HOST,
  tlsOptions,
  wsPort: WS_PORT,
  accounts,
  admins,
  rooms,
  startedAt,
});

function shutdown(signal) {
  console.log(`\n[srv] Received ${signal}, shutting down...`);
  wss.close(() => {
    adminServer.close(() => {
      process.exit(0);
    });
  });
  setTimeout(() => process.exit(0), 2000).unref();
}

process.on('SIGINT', () => shutdown('SIGINT'));
process.on('SIGTERM', () => shutdown('SIGTERM'));
