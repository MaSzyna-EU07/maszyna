/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import { fileURLToPath } from 'node:url';
import { UserError } from './credentials.js';
import { HashingBusyError } from './cryptoUtil.js';
import {
  HTTP_TIMEOUTS,
  MAX_PANEL_BODY_BYTES,
  MAX_PANEL_SESSIONS,
  PANEL_IDLE_MS,
  PANEL_LOGIN_LIMITS,
  PANEL_SESSION_MS,
  SOCKETS,
} from './limits.js';
import { addressKey, clientAddress, createGuardedServer } from './net.js';
import { LoginGuard, monotonicNow } from './rateLimiter.js';
import { cleanText, logSafe } from './text.js';

const PUBLIC_DIR = path.join(path.dirname(fileURLToPath(import.meta.url)), '..', 'public');

// The only files served, read once at the start: no part of a request ever becomes a path.
const STATIC_FILES = new Map(
  [
    ['/', 'index.html', 'text/html'],
    ['/app.js', 'app.js', 'application/javascript'],
    ['/style.css', 'style.css', 'text/css'],
  ].map(([url, file, type]) => [url, { type: `${type}; charset=utf-8`, body: fs.readFileSync(path.join(PUBLIC_DIR, file)) }])
);

const SECURITY_HEADERS = {
  'Content-Security-Policy':
    "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'self'; base-uri 'none'; form-action 'self'; frame-ancestors 'none'",
  'X-Content-Type-Options': 'nosniff',
  'X-Frame-Options': 'DENY',
  'Referrer-Policy': 'no-referrer',
  'Cross-Origin-Opener-Policy': 'same-origin',
  'Cross-Origin-Resource-Policy': 'same-origin',
  'Cache-Control': 'no-store',
};

async function readJsonBody(req) {
  if (Number(req.headers['content-length'] ?? 0) > MAX_PANEL_BODY_BYTES) throw new UserError('Za duże żądanie.', 413);
  const chunks = [];
  let total = 0;
  for await (const chunk of req) {
    total += chunk.length;
    if (total > MAX_PANEL_BODY_BYTES) throw new UserError('Za duże żądanie.', 413);
    chunks.push(chunk);
  }
  if (total === 0) return {};
  if (!/^application\/json\b/i.test(req.headers['content-type'] ?? '')) throw new UserError('Oczekiwano JSON.', 415);
  let body;
  try {
    body = JSON.parse(Buffer.concat(chunks).toString('utf8'));
  } catch {
    throw new UserError('Nieprawidłowy JSON.');
  }
  if (!body || typeof body !== 'object' || Array.isArray(body)) throw new UserError('Nieprawidłowy JSON.');
  return body;
}

// A browser says with every request that changes something which site it comes from; those of other sites are refused, beside
// SameSite=Strict. A page can't set these headers.
function isFromOtherSite(req) {
  const { origin, host } = req.headers;
  const site = req.headers['sec-fetch-site'];
  if (site !== undefined) return site !== 'same-origin';
  if (origin === undefined) return false;
  return !URL.canParse(origin) || new URL(origin).host !== host;
}

function readCookie(req, name) {
  for (const part of (req.headers.cookie ?? '').split(';')) {
    const idx = part.indexOf('=');
    if (idx > 0 && part.slice(0, idx).trim() === name) return part.slice(idx + 1).trim();
  }
  return null;
}

// The sessions of the panel. They are kept under a hash of their token, so that finding one doesn't compare the token itself.
class PanelSessions {
  byHash = new Map();

  static hash(token) {
    return crypto.createHash('sha256').update(token).digest('hex');
  }

  create({ id, login }) {
    this.dropWhere((session) => !PanelSessions.isValid(session));
    if (this.byHash.size >= MAX_PANEL_SESSIONS) this.byHash.delete(this.byHash.keys().next().value);
    const token = crypto.randomBytes(32).toString('hex');
    const now = monotonicNow();
    this.byHash.set(PanelSessions.hash(token), { adminId: id, login, createdAt: now, usedAt: now });
    return token;
  }

  static isValid({ createdAt, usedAt }) {
    const now = monotonicNow();
    return now - createdAt < PANEL_SESSION_MS && now - usedAt < PANEL_IDLE_MS;
  }

  find(token) {
    const session = token ? this.byHash.get(PanelSessions.hash(token)) : undefined;
    if (!session || !PanelSessions.isValid(session)) return null;
    session.usedAt = monotonicNow();
    return session;
  }

  dropWhere(condition) {
    for (const [hash, session] of this.byHash) {
      if (condition(session)) this.byHash.delete(hash);
    }
  }
}

function leadVehicle(session) {
  const lead = session.state?.[0];
  return { speedKmh: lead ? Number((lead.vel ?? 0).toFixed(1)) : 0, pos: lead?.pos ?? null };
}

// What an account was changed to, in the sessions of its player.
function applyAccountChange(rooms, session, updated) {
  const muteChanged = session.muted !== updated.muted;
  const roleChanged = session.role !== updated.role;
  session.login = updated.login;
  session.email = updated.email;
  session.muted = updated.muted;
  session.role = updated.role;
  if (muteChanged && session.ws.readyState === 1) {
    session.ws.send(JSON.stringify({ type: 'mute_status', muted: updated.muted }));
  }
  if (!roleChanged) return;
  if (session.ws.readyState === 1) {
    session.ws.send(JSON.stringify({ type: 'role_status', role: updated.role }));
  }
  rooms.broadcast(session.sceneryKey, {
    type: 'dispatcher_presence',
    count: rooms.getDispatcherCount(session.sceneryKey),
  });
}

function kickAccountSessions(rooms, accountId, code) {
  for (const s of rooms.findByAccountId(accountId)) {
    rooms.kickPlayer(s.id, code);
  }
}

// The requests that need a logged-in administrator: method, path (with at most one id) and what they do.
// Each returns the fields of the answer; `status` is its HTTP status when it isn't 200.
function sessionRoutes({ port, wsPort, accounts, admins, rooms, startedAt, panelSessions, logins }) {
  const startedAtMs = monotonicNow(); // the clock of the machine may be set while the server runs
  return [
    ['GET', /^\/api\/admin\/me$/, ({ session }) => ({ admin: { id: session.adminId, login: session.login } })],
    [
      'PATCH',
      /^\/api\/admin\/password$/,
      async ({ session, body, address }) => {
        if (logins.begin(session.login, address)) throw new UserError('Zbyt wiele prób. Spróbuj później.', 429);
        await admins.updatePassword(session.adminId, body.currentPassword, body.newPassword);
        logins.succeeded(session.login, address);
        panelSessions.dropWhere((other) => other.adminId === session.adminId && other !== session);
        return {};
      },
    ],
    ['GET', /^\/api\/admins$/, () => ({ admins: admins.list() })],
    [
      'POST',
      /^\/api\/admins$/,
      async ({ body }) => ({ status: 201, admin: await admins.create({ login: body.login, password: body.password }) }),
    ],
    [
      'DELETE',
      /^\/api\/admins\/([^/]+)$/,
      ({ id, session }) => {
        if (id === session.adminId) throw new UserError('Nie możesz usunąć aktualnie zalogowanego konta administratora.');
        if (!admins.delete(id)) throw new UserError('Nie znaleziono konta administratora.', 404);
        panelSessions.dropWhere((other) => other.adminId === id);
        return {};
      },
    ],
    [
      'GET',
      /^\/api\/status$/,
      () => ({
        wsPort,
        adminPort: port,
        startedAt: new Date(startedAt).toISOString(),
        uptimeSeconds: Math.floor((monotonicNow() - startedAtMs) / 1000),
        accountCount: accounts.list().length,
        ...rooms.getStatus(),
      }),
    ],
    ['GET', /^\/api\/accounts$/, () => ({ accounts: accounts.list() })],
    [
      'POST',
      /^\/api\/accounts$/,
      async ({ body: { email, login, password, role } }) => ({
        status: 201,
        account: await accounts.create({ email, login, password, role }),
      }),
    ],
    [
      'PATCH',
      /^\/api\/accounts\/([^/]+)$/,
      async ({ id, body: { email, login, password, muted, role } }) => {
        const updated = await accounts.update(id, { email, login, password, muted, role });
        if (!updated) throw new UserError('Nie znaleziono konta.', 404);
        // a changed password ends the player's sessions, as it does the administrator's
        if (password !== undefined && String(password).length > 0) {
          kickAccountSessions(rooms, id, 'password_changed');
        }
        for (const s of rooms.findByAccountId(id)) applyAccountChange(rooms, s, updated);
        return { account: updated };
      },
    ],
    [
      'DELETE',
      /^\/api\/accounts\/([^/]+)$/,
      ({ id }) => {
        const deleted = accounts.delete(id);
        if (!deleted) throw new UserError('Nie znaleziono konta.', 404);
        kickAccountSessions(rooms, id, 'account_deleted');
        return { deleted: { id: deleted.id, login: deleted.login } };
      },
    ],
    [
      'POST',
      /^\/api\/players\/([^/]+)\/stop$/,
      ({ id, body }) => {
        const player = rooms.players.get(id);
        if (!player) throw new UserError('Gracz nie jest połączony.', 404);
        const active = body.active === undefined || Boolean(body.active);
        player.adminStopped = active;
        if (player.ws.readyState === 1) {
          player.ws.send(JSON.stringify({ type: 'admin_stop', active }));
        }
        return { active };
      },
    ],
    [
      'POST',
      /^\/api\/players\/([^/]+)\/kick$/,
      ({ id, body }) => {
        const reason = cleanText(body.reason, 200).trim() || undefined;
        if (!rooms.kickPlayer(id, 'kicked_by_admin', reason)) throw new UserError('Gracz nie jest połączony.', 404);
        return {};
      },
    ],
    [
      'GET',
      /^\/api\/rooms\/([^/]+)\/map$/,
      ({ id: scenery }) => ({
        scenery,
        segments: rooms.getTrackMap(scenery) ?? [],
        players: rooms.getRoomPlayers(scenery).map((s) => ({
          id: s.id,
          login: s.login,
          role: s.role,
          ...leadVehicle(s),
          vehicles: s.state.map((v) => v.pos),
        })),
      }),
    ],
  ];
}

function findRoute(routes, method, pathname) {
  for (const [routeMethod, pattern, run] of routes) {
    const match = routeMethod === method ? pattern.exec(pathname) : null;
    if (!match) continue;
    try {
      return { run, id: match[1] === undefined ? undefined : decodeURIComponent(match[1]) };
    } catch {
      return null; // not a valid encoding
    }
  }
  return null;
}

function describeError(err) {
  if (err instanceof UserError) return { status: err.status, error: err.message };
  if (err instanceof HashingBusyError) return { status: 503, error: 'Serwer jest zajęty. Spróbuj za chwilę.' };
  console.error('[admin] Request error:', logSafe(err?.message));
  return { status: 500, error: 'Błąd serwera.' };
}

export function createAdminServer({
  port,
  host = '127.0.0.1',
  tlsOptions = null,
  trustProxy = false,
  wsPort,
  accounts,
  admins,
  rooms,
  startedAt,
  httpTimeouts = HTTP_TIMEOUTS,
}) {
  const panelSessions = new PanelSessions();
  const logins = new LoginGuard(PANEL_LOGIN_LIMITS);
  const routes = sessionRoutes({ port, wsPort, accounts, admins, rooms, startedAt, panelSessions, logins });

  // the proxy the owner trusts gives the TLS
  const secure = Boolean(tlsOptions) || trustProxy;
  const headers = secure ? { ...SECURITY_HEADERS, 'Strict-Transport-Security': 'max-age=31536000' } : SECURITY_HEADERS;
  const cookieName = secure ? '__Host-eu07_admin_session' : 'eu07_admin_session';
  const cookie = (token, maxAge) =>
    `${cookieName}=${token}; HttpOnly; SameSite=Strict; Path=/; Max-Age=${maxAge}${secure ? '; Secure' : ''}`;

  function send(res, status, type, body, extraHeaders = {}) {
    if (res.headersSent || res.destroyed) return;
    res.writeHead(status, { ...headers, 'Content-Type': type, 'Content-Length': Buffer.byteLength(body), ...extraHeaders });
    res.end(body);
  }

  function sendJson(res, status, data, extraHeaders = {}) {
    send(res, status, 'application/json; charset=utf-8', JSON.stringify({ ok: status < 400, ...data }), extraHeaders);
  }

  async function logIn(req, res, address) {
    const body = await readJsonBody(req);
    const login = String(body.login ?? '').slice(0, 128);
    if (logins.begin(login, address)) {
      throw new UserError('Zbyt wiele prób logowania.', 429);
    }
    const verified = await admins.verify(login, body.password);
    if (!verified) {
      // without the login: people type their password there by mistake
      console.warn(`[admin] Failed login from ${address}`);
      throw new UserError('Nieprawidłowy login lub hasło administratora.', 401);
    }
    logins.succeeded(login, address);
    const token = panelSessions.create(verified);
    console.log(`[admin] ${logSafe(verified.login)} logged in from ${address}`);
    sendJson(res, 200, { admin: verified }, { 'Set-Cookie': cookie(token, Math.floor(PANEL_SESSION_MS / 1000)) });
  }

  async function runSessionRoute(req, res, pathname, address) {
    const session = panelSessions.find(readCookie(req, cookieName));
    if (!session) throw new UserError('Wymagane logowanie administratora.', 401);
    const route = findRoute(routes, req.method, pathname);
    if (!route) throw new UserError('Not found', 404);
    const body = req.method === 'GET' ? {} : await readJsonBody(req);
    const { status = 200, ...data } = await route.run({ id: route.id, session, body, address });
    if (req.method !== 'GET') {
      console.log(`[admin] ${logSafe(session.login)}: ${req.method} ${logSafe(pathname)}`);
    }
    sendJson(res, status, data);
  }

  async function answer(req, res) {
    const [pathname] = (req.url ?? '/').split('?');
    const file = req.method === 'GET' ? STATIC_FILES.get(pathname) : undefined;
    if (file) {
      send(res, 200, file.type, file.body);
      return;
    }
    if (req.method !== 'GET' && isFromOtherSite(req)) throw new UserError('Żądanie z innej strony.', 403);
    const address = addressKey(clientAddress(req, trustProxy));
    if (req.method === 'POST' && pathname === '/api/admin/login') {
      await logIn(req, res, address);
      return;
    }
    if (req.method === 'POST' && pathname === '/api/admin/logout') {
      const session = panelSessions.find(readCookie(req, cookieName));
      panelSessions.dropWhere((other) => other === session);
      sendJson(res, 200, {}, { 'Set-Cookie': cookie('', 0) });
      return;
    }
    await runSessionRoute(req, res, pathname, address);
  }

  const handler = async (req, res) => {
    try {
      await answer(req, res);
    } catch (err) {
      const { status, error } = describeError(err);
      // what is left of a refused request isn't read
      sendJson(res, status, { error }, status === 413 ? { Connection: 'close' } : {});
    }
  };

  const { total, perAddress } = SOCKETS.panel;
  const server = createGuardedServer({
    tlsOptions,
    handler,
    sockets: { total, perAddress: trustProxy ? total : perAddress },
    timeouts: httpTimeouts,
  });

  server.listen(port, host, () => {
    const proto = tlsOptions ? 'https' : 'http';
    console.log(`[admin] Admin panel listening on ${proto}://${host}:${port}`);
  });

  return server;
}
