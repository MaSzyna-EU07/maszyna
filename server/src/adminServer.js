/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import http from 'node:http';
import https from 'node:https';
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import { fileURLToPath } from 'node:url';

const SERVER_ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const PUBLIC_DIR = path.join(SERVER_ROOT, 'public');
const SESSION_COOKIE = 'eu07_admin_session';
const SESSION_TTL_MS = 24 * 60 * 60 * 1000;
const CSP_HEADER =
  "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'; frame-ancestors 'none'";

function sendJson(res, status, data, extraHeaders = {}) {
  const body = JSON.stringify(data);
  res.writeHead(status, {
    'Content-Type': 'application/json; charset=utf-8',
    'Content-Length': Buffer.byteLength(body),
    'Cache-Control': 'no-store',
    'X-Content-Type-Options': 'nosniff',
    ...extraHeaders,
  });
  res.end(body);
}

async function readJsonBody(req) {
  const chunks = [];
  let total = 0;
  for await (const chunk of req) {
    total += chunk.length;
    if (total > 64 * 1024) {
      throw new Error('Request body too large');
    }
    chunks.push(chunk);
  }
  const raw = Buffer.concat(chunks).toString('utf8');
  return raw ? JSON.parse(raw) : {};
}

function parseCookies(req) {
  const header = req.headers.cookie || '';
  const cookies = Object.create(null);
  for (const part of header.split(';')) {
    const idx = part.indexOf('=');
    if (idx > 0) {
      const k = part.slice(0, idx).trim();
      const v = part.slice(idx + 1).trim();
      if (k !== '__proto__' && k !== 'constructor' && k !== 'prototype') {
        cookies[k] = decodeURIComponent(v);
      }
    }
  }
  return cookies;
}

function kickAccountSessions(rooms, accountId, reason) {
  for (const s of rooms.findByAccountId(accountId)) {
    rooms.kickPlayer(s.id, reason);
  }
}

export function createAdminServer({ port, host = '127.0.0.1', tlsOptions = null, wsPort, accounts, admins, rooms, startedAt }) {
  const sessions = new Map();
  const loginAttempts = new Map();

  function checkLoginRateLimit(ip) {
    const now = Date.now();
    let entry = loginAttempts.get(ip);
    if (!entry || now > entry.resetAt) {
      entry = { count: 0, resetAt: now + 60000 };
      loginAttempts.set(ip, entry);
    }
    entry.count++;
    return entry.count <= 15;
  }

  function getSession(req) {
    const cookies = parseCookies(req);
    const token = cookies[SESSION_COOKIE];
    if (!token) return null;
    const sess = sessions.get(token);
    if (!sess) return null;
    if (Date.now() > sess.expiresAt) {
      sessions.delete(token);
      return null;
    }
    return { token, ...sess };
  }

  const handler = async (req, res) => {
    try {
      const proto = tlsOptions ? 'https' : 'http';
      const url = new URL(req.url ?? '/', `${proto}://${req.headers.host ?? 'localhost'}`);
      const pathname = url.pathname;
      const cookieFlags = `HttpOnly; SameSite=Strict; Path=/${tlsOptions ? '; Secure' : ''}`;

      if (req.method === 'GET' && pathname === '/') {
        const html = fs.readFileSync(path.join(PUBLIC_DIR, 'index.html'), 'utf8');
        res.writeHead(200, {
          'Content-Type': 'text/html; charset=utf-8',
          'Content-Length': Buffer.byteLength(html),
          'Cache-Control': 'no-store',
          'Content-Security-Policy': CSP_HEADER,
          'X-Content-Type-Options': 'nosniff',
        });
        res.end(html);
        return;
      }

      if (req.method === 'GET' && pathname === '/app.js') {
        const js = fs.readFileSync(path.join(PUBLIC_DIR, 'app.js'), 'utf8');
        res.writeHead(200, {
          'Content-Type': 'application/javascript; charset=utf-8',
          'Content-Length': Buffer.byteLength(js),
          'Cache-Control': 'no-store',
          'X-Content-Type-Options': 'nosniff',
        });
        res.end(js);
        return;
      }

      if (req.method === 'POST' && pathname === '/api/admin/login') {
        const ip = req.socket?.remoteAddress || 'unknown';
        if (!checkLoginRateLimit(ip)) {
          sendJson(res, 429, { ok: false, error: 'Zbyt wiele prób logowania.' });
          return;
        }
        const body = await readJsonBody(req);
        const verified = await admins.verify(body.login, body.password);
        if (!verified) {
          sendJson(res, 401, { ok: false, error: 'Nieprawidłowy login lub hasło administratora.' });
          return;
        }
        const token = crypto.randomBytes(32).toString('hex');
        sessions.set(token, {
          adminId: verified.id,
          login: verified.login,
          expiresAt: Date.now() + SESSION_TTL_MS,
        });
        sendJson(
          res,
          200,
          { ok: true, admin: verified },
          { 'Set-Cookie': `${SESSION_COOKIE}=${token}; ${cookieFlags}; Max-Age=86400` }
        );
        return;
      }

      if (req.method === 'POST' && pathname === '/api/admin/logout') {
        const sess = getSession(req);
        if (sess) sessions.delete(sess.token);
        sendJson(
          res,
          200,
          { ok: true },
          { 'Set-Cookie': `${SESSION_COOKIE}=; ${cookieFlags}; Max-Age=0` }
        );
        return;
      }

      const session = getSession(req);
      if (!session) {
        sendJson(res, 401, { ok: false, error: 'Wymagane logowanie administratora.' });
        return;
      }

      if (req.method === 'GET' && pathname === '/api/admin/me') {
        sendJson(res, 200, { ok: true, admin: { id: session.adminId, login: session.login } });
        return;
      }

      if (req.method === 'PATCH' && pathname === '/api/admin/password') {
        const body = await readJsonBody(req);
        await admins.updatePassword(session.adminId, body.currentPassword, body.newPassword);
        for (const [tok, s] of sessions.entries()) {
          if (s.adminId === session.adminId && tok !== session.token) {
            sessions.delete(tok);
          }
        }
        sendJson(res, 200, { ok: true });
        return;
      }

      if (req.method === 'GET' && pathname === '/api/admins') {
        sendJson(res, 200, { ok: true, admins: admins.list() });
        return;
      }

      if (req.method === 'POST' && pathname === '/api/admins') {
        const body = await readJsonBody(req);
        const created = await admins.create({ login: body.login, password: body.password });
        sendJson(res, 201, { ok: true, admin: created });
        return;
      }

      const deleteAdminMatch = pathname.match(/^\/api\/admins\/([^/]+)$/);
      if (req.method === 'DELETE' && deleteAdminMatch) {
        const id = decodeURIComponent(deleteAdminMatch[1]);
        if (id === session.adminId) {
          sendJson(res, 400, { ok: false, error: 'Nie możesz usunąć aktualnie zalogowanego konta administratora.' });
          return;
        }
        const deleted = admins.delete(id);
        if (!deleted) {
          sendJson(res, 404, { ok: false, error: 'Nie znaleziono konta administratora.' });
          return;
        }
        for (const [tok, s] of sessions.entries()) {
          if (s.adminId === id) sessions.delete(tok);
        }
        sendJson(res, 200, { ok: true });
        return;
      }

      if (req.method === 'GET' && pathname === '/api/status') {
        const roomStatus = rooms.getStatus();
        sendJson(res, 200, {
          ok: true,
          wsPort,
          adminPort: port,
          startedAt: new Date(startedAt).toISOString(),
          uptimeSeconds: Math.floor((Date.now() - startedAt) / 1000),
          accountCount: accounts.list().length,
          ...roomStatus,
        });
        return;
      }

      if (req.method === 'GET' && pathname === '/api/accounts') {
        sendJson(res, 200, { ok: true, accounts: accounts.list() });
        return;
      }

      if (req.method === 'POST' && pathname === '/api/accounts') {
        const body = await readJsonBody(req);
        const created = await accounts.create({
          email: body.email,
          login: body.login,
          password: body.password,
          role: body.role,
        });
        sendJson(res, 201, { ok: true, account: created });
        return;
      }

      const editAccMatch = pathname.match(/^\/api\/accounts\/([^/]+)$/);
      if (req.method === 'PATCH' && editAccMatch) {
        const id = decodeURIComponent(editAccMatch[1]);
        const body = await readJsonBody(req);
        const updated = await accounts.update(id, {
          email: body.email,
          login: body.login,
          password: body.password,
          muted: body.muted,
          role: body.role,
        });
        if (!updated) {
          sendJson(res, 404, { ok: false, error: 'Nie znaleziono konta.' });
          return;
        }
        // a changed password ends the player's sessions, as it does the administrator's
        if (body.password !== undefined && String(body.password).length > 0) {
          kickAccountSessions(rooms, id, 'Hasło konta zostało zmienione przez administratora.');
        }
        for (const s of rooms.findByAccountId(id)) {
          const muteChanged = s.muted !== updated.muted;
          const roleChanged = s.role !== updated.role;
          s.login = updated.login;
          s.email = updated.email;
          s.muted = updated.muted;
          s.role = updated.role;
          if (muteChanged && s.ws.readyState === 1) {
            s.ws.send(JSON.stringify({ type: 'mute_status', muted: updated.muted }));
          }
          if (roleChanged) {
            if (s.ws.readyState === 1) {
              s.ws.send(JSON.stringify({ type: 'role_status', role: updated.role }));
            }
            rooms.broadcast(s.sceneryKey, {
              type: 'dispatcher_presence',
              count: rooms.getDispatcherCount(s.sceneryKey),
            });
          }
        }
        sendJson(res, 200, { ok: true, account: updated });
        return;
      }

      const deleteAccMatch = pathname.match(/^\/api\/accounts\/([^/]+)$/);
      if (req.method === 'DELETE' && deleteAccMatch) {
        const id = decodeURIComponent(deleteAccMatch[1]);
        const deleted = accounts.delete(id);
        if (!deleted) {
          sendJson(res, 404, { ok: false, error: 'Nie znaleziono konta.' });
          return;
        }
        for (const s of rooms.findByAccountId(id)) {
          rooms.kickPlayer(s.id, 'Konto zostało usunięte przez administratora.');
        }
        sendJson(res, 200, { ok: true, deleted: { id: deleted.id, login: deleted.login } });
        return;
      }

      const stopMatch = pathname.match(/^\/api\/players\/([^/]+)\/stop$/);
      if (req.method === 'POST' && stopMatch) {
        const playerId = decodeURIComponent(stopMatch[1]);
        const body = await readJsonBody(req).catch(() => ({}));
        const active = body.active !== undefined ? Boolean(body.active) : true;
        const sessionObj = rooms.players.get(playerId);
        if (!sessionObj) {
          sendJson(res, 404, { ok: false, error: 'Gracz nie jest połączony.' });
          return;
        }
        sessionObj.adminStopped = active;
        if (sessionObj.ws.readyState === 1) {
          sessionObj.ws.send(JSON.stringify({ type: 'admin_stop', active }));
        }
        sendJson(res, 200, { ok: true, active });
        return;
      }

      const mapMatch = pathname.match(/^\/api\/rooms\/([^/]+)\/map$/);
      if (req.method === 'GET' && mapMatch) {
        const scenery = decodeURIComponent(mapMatch[1]);
        const segments = rooms.getTrackMap(scenery);
        const players = rooms.getRoomPlayers(scenery, null).map((s) => {
          const lead = Array.isArray(s.state) && s.state.length > 0 ? s.state[0] : null;
          return {
            id: s.id,
            login: s.login,
            role: s.role,
            speedKmh: lead ? Number((lead.vel ?? 0).toFixed(1)) : 0,
            pos: lead ? lead.pos : null,
            vehicles: Array.isArray(s.state) ? s.state.map((v) => v.pos).filter(Boolean) : [],
          };
        });
        sendJson(res, 200, { ok: true, scenery, segments: segments ?? [], players });
        return;
      }

      const kickMatch = pathname.match(/^\/api\/players\/([^/]+)\/kick$/);
      if (req.method === 'POST' && kickMatch) {
        const playerId = decodeURIComponent(kickMatch[1]);
        let reason = 'Wyrzucony przez administratora.';
        try {
          const body = await readJsonBody(req);
          if (body && typeof body.reason === 'string' && body.reason.trim()) {
            reason = body.reason.trim();
          }
        } catch {
          // ignore
        }
        const kicked = rooms.kickPlayer(playerId, reason);
        if (!kicked) {
          sendJson(res, 404, { ok: false, error: 'Gracz nie jest połączony.' });
          return;
        }
        sendJson(res, 200, { ok: true });
        return;
      }

      sendJson(res, 404, { ok: false, error: 'Not found' });
    } catch (err) {
      sendJson(res, 400, { ok: false, error: err.message || 'Bad request' });
    }
  };

  const server = tlsOptions ? https.createServer(tlsOptions, handler) : http.createServer(handler);

  server.listen(port, host, () => {
    const proto = tlsOptions ? 'https' : 'http';
    console.log(`[admin] Admin panel listening on ${proto}://${host}:${port}`);
  });

  return server;
}
