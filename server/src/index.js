import { AccountStore } from './accounts.js';
import { AdminStore } from './admins.js';
import { RoomManager } from './rooms.js';
import { createWsServer } from './wsServer.js';
import { createAdminServer } from './adminServer.js';

const WS_PORT = Number(process.env.WS_PORT || 42400);
const ADMIN_PORT = Number(process.env.ADMIN_PORT || 5000);

const startedAt = Date.now();
const accounts = new AccountStore();
const admins = new AdminStore();
const rooms = new RoomManager();

const wss = createWsServer({
  port: WS_PORT,
  accounts,
  rooms,
});

const adminServer = createAdminServer({
  port: ADMIN_PORT,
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
