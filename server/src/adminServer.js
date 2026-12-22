import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';

const PUBLIC_DIR = path.resolve(process.cwd(), 'public');
const SESSION_COOKIE = 'eu07_admin_session';
const SESSION_TTL_MS = 24 * 60 * 60 * 1000;

function sendJson(res, status, data, extraHeaders = {}) {
  const body = JSON.stringify(data);
  res.writeHead(status, {
    'Content-Type': 'application/json; charset=utf-8',
    'Content-Length': Buffer.byteLength(body),
    'Cache-Control': 'no-store',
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
  const cookies = {};
  for (const part of header.split(';')) {
    const idx = part.indexOf('=');
    if (idx > 0) {
      const k = part.slice(0, idx).trim();
      const v = part.slice(idx + 1).trim();
      cookies[k] = decodeURIComponent(v);
    }
  }
  return cookies;
}

export function createAdminServer({ port, wsPort, accounts, admins, rooms, startedAt }) {
  const sessions = new Map(); // token -> { adminId, login, expiresAt }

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

  const server = http.createServer(async (req, res) => {
    try {
      const url = new URL(req.url ?? '/', `http://${req.headers.host ?? 'localhost'}`);
      const pathname = url.pathname;

      if (req.method === 'GET' && pathname === '/') {
        const htmlPath = path.join(PUBLIC_DIR, 'index.html');
        const html = fs.readFileSync(htmlPath, 'utf8');
        res.writeHead(200, {
          'Content-Type': 'text/html; charset=utf-8',
          'Content-Length': Buffer.byteLength(html),
          'Cache-Control': 'no-store',
        });
        res.end(html);
        return;
      }

      if (req.method === 'POST' && pathname === '/api/admin/login') {
        const body = await readJsonBody(req);
        const verified = admins.verify(body.login, body.password);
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
          { 'Set-Cookie': `${SESSION_COOKIE}=${token}; HttpOnly; SameSite=Lax; Path=/; Max-Age=86400` }
        );
        return;
      }

      if (req.method === 'POST' && pathname === '/api/admin/logout') {
        const sess = getSession(req);
        if (sess) {
          sessions.delete(sess.token);
        }
        sendJson(
          res,
          200,
          { ok: true },
          { 'Set-Cookie': `${SESSION_COOKIE}=; HttpOnly; SameSite=Lax; Path=/; Max-Age=0` }
        );
        return;
      }

      // All endpoints below require a valid admin session
      const session = getSession(req);
      if (!session) {
        sendJson(res, 401, { ok: false, error: 'Wymagane logowanie administratora.' });
        return;
      }

      if (req.method === 'GET' && pathname === '/api/admin/me') {
        sendJson(res, 200, { ok: true, admin: { id: session.adminId, login: session.login } });
        return;
      }

      if (req.method === 'GET' && pathname === '/api/admins') {
        sendJson(res, 200, { ok: true, admins: admins.list() });
        return;
      }

      if (req.method === 'POST' && pathname === '/api/admins') {
        const body = await readJsonBody(req);
        const created = admins.create({ login: body.login, password: body.password });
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
          if (s.adminId === id) {
            sessions.delete(tok);
          }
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
        const created = accounts.create({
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
        const updated = accounts.update(id, {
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
        const session = rooms.players.get(playerId);
        if (!session) {
          sendJson(res, 404, { ok: false, error: 'Gracz nie jest połączony.' });
          return;
        }
        session.adminStopped = active;
        if (session.ws.readyState === 1) {
          session.ws.send(JSON.stringify({ type: 'admin_stop', active }));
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
          // ignore empty/invalid body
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
  });

  server.listen(port, () => {
    console.log(`[admin] Admin panel listening on http://0.0.0.0:${port}`);
  });

  return server;
}
