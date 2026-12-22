import http from 'node:http';
import https from 'node:https';
import crypto from 'node:crypto';
import { WebSocketServer } from 'ws';
import { normalizeSceneryName } from './rooms.js';
import { validateClientMessage } from './protocol.js';

const MAX_AUTH_ATTEMPTS_PER_MIN = 10;
const MAX_ACCOUNT_FAILS_PER_MIN = 5;
const MAX_UNAUTH_CONNECTIONS = 64;
const MAX_MESSAGES_PER_SEC = 80;
const TYPE_RATE_LIMITS = new Map([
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

export function createWsServer({ port, host = '127.0.0.1', tlsOptions = null, accounts, rooms }) {
  const httpServer = tlsOptions
    ? https.createServer(tlsOptions, (_req, res) => {
        res.writeHead(426, { 'Content-Type': 'text/plain' });
        res.end('WebSocket upgrade required');
      })
    : http.createServer((_req, res) => {
        res.writeHead(426, { 'Content-Type': 'text/plain' });
        res.end('WebSocket upgrade required');
      });

  const wss = new WebSocketServer({
    server: httpServer,
    maxPayload: 512 * 1024,
  });

  const authAttempts = new Map();
  const accountFails = new Map();
  let unauthConnections = 0;

  function checkRateBucket(map, key, limit) {
    const now = Date.now();
    let entry = map.get(key);
    if (!entry || now > entry.resetAt) {
      entry = { count: 0, resetAt: now + 60000 };
      map.set(key, entry);
    }
    entry.count++;
    if (map.size > 5000) {
      for (const [k, v] of map.entries()) {
        if (now > v.resetAt) map.delete(k);
      }
    }
    return entry.count <= limit;
  }

  function isAccountLocked(loginKey) {
    const entry = accountFails.get(loginKey);
    if (!entry) return false;
    if (Date.now() > entry.resetAt) {
      accountFails.delete(loginKey);
      return false;
    }
    return entry.count >= MAX_ACCOUNT_FAILS_PER_MIN;
  }

  const heartbeatInterval = setInterval(() => {
    for (const ws of wss.clients) {
      if (ws.isAlive === false) {
        ws.terminate();
        continue;
      }
      ws.isAlive = false;
      ws.ping();
    }
  }, 15000);

  wss.on('close', () => {
    clearInterval(heartbeatInterval);
  });

  wss.on('connection', (ws, req) => {
    if (unauthConnections >= MAX_UNAUTH_CONNECTIONS) {
      ws.close(4008, 'Too many pending connections');
      return;
    }
    unauthConnections++;
    let countedAsUnauth = true;
    const decUnauth = () => {
      if (countedAsUnauth) {
        countedAsUnauth = false;
        unauthConnections = Math.max(0, unauthConnections - 1);
      }
    };

    ws.isAlive = true;
    ws.on('pong', () => {
      ws.isAlive = true;
    });

    const remoteIp = req.socket?.remoteAddress || 'unknown';
    let session = null;
    let authInProgress = false;
    let msgWindowStart = Date.now();
    let msgCount = 0;
    const typeCounts = new Map();
    let pendingTrackChunks = null;

    const authTimeout = setTimeout(() => {
      if (!session) {
        try {
          ws.send(JSON.stringify({ type: 'auth_error', reason: 'Przekroczono czas autoryzacji.' }));
          ws.close(4001, 'Auth timeout');
        } catch {
          ws.terminate();
        }
      }
    }, 10000);

    ws.on('message', async (raw) => {
      try {
        if (session?.kicked) return;

        const now = Date.now();
        if (now - msgWindowStart >= 1000) {
          msgWindowStart = now;
          msgCount = 0;
          typeCounts.clear();
        }
        msgCount++;
        if (msgCount > MAX_MESSAGES_PER_SEC) {
          ws.close(4008, 'Rate limit exceeded');
          return;
        }

        const msg = validateClientMessage(raw);
        if (!msg) return;

        const typeLimit = TYPE_RATE_LIMITS.get(msg.type);
        if (typeLimit !== undefined) {
          const nextTypeCount = (typeCounts.get(msg.type) ?? 0) + 1;
          typeCounts.set(msg.type, nextTypeCount);
          if (nextTypeCount > typeLimit) {
            return;
          }
        }

        if (msg.type === 'ping') {
          if (ws.readyState === 1) {
            ws.send(JSON.stringify({ type: 'pong', t: msg.t }));
          }
          return;
        }

        if (!session) {
          if (msg.type !== 'auth') {
            ws.send(JSON.stringify({ type: 'auth_error', reason: 'Wymagana autoryzacja.' }));
            ws.close(4001, 'Unauthorized');
            return;
          }
          if (authInProgress) {
            ws.send(JSON.stringify({ type: 'auth_error', reason: 'Logowanie w toku.' }));
            ws.close(4001, 'Duplicate auth');
            return;
          }
          authInProgress = true;

          if (!checkRateBucket(authAttempts, remoteIp, MAX_AUTH_ATTEMPTS_PER_MIN)) {
            ws.send(JSON.stringify({ type: 'auth_error', reason: 'Zbyt wiele prób logowania. Spróbuj za minutę.' }));
            ws.close(4001, 'Rate limited');
            return;
          }

          const loginKey = msg.login.toLowerCase();
          if (isAccountLocked(loginKey)) {
            ws.send(JSON.stringify({ type: 'auth_error', reason: 'Konto tymczasowo zablokowane po błędnych próbach.' }));
            ws.close(4001, 'Account rate limited');
            return;
          }

          const scenery = normalizeSceneryName(msg.scenery);
          if (!scenery) {
            ws.send(JSON.stringify({ type: 'auth_error', reason: 'Brak nazwy scenerii.' }));
            ws.close(4002, 'Missing scenery');
            return;
          }

          const capacityBefore = rooms.canJoin(scenery);
          if (!capacityBefore.ok) {
            ws.send(JSON.stringify({ type: 'auth_error', reason: capacityBefore.reason }));
            ws.close(4002, 'Room limit reached');
            return;
          }

          const verified = await accounts.verify(msg.login, msg.password);
          if (ws.readyState !== 1) return;
          if (!verified) {
            checkRateBucket(accountFails, loginKey, MAX_ACCOUNT_FAILS_PER_MIN);
            ws.send(JSON.stringify({ type: 'auth_error', reason: 'Nieprawidłowy login lub hasło.' }));
            ws.close(4001, 'Invalid credentials');
            return;
          }
          accountFails.delete(loginKey);

          const capacityAfter = rooms.canJoin(scenery);
          if (!capacityAfter.ok) {
            ws.send(JSON.stringify({ type: 'auth_error', reason: capacityAfter.reason }));
            ws.close(4002, 'Room limit reached');
            return;
          }

          clearTimeout(authTimeout);
          decUnauth();

          for (const existing of rooms.findByLogin(verified.login)) {
            rooms.kickPlayer(existing.id, 'Zalogowano ponownie z innego połączenia.');
          }

          session = {
            id: crypto.randomUUID(),
            accountId: verified.id,
            login: verified.login,
            email: verified.email,
            muted: Boolean(verified.muted),
            role: verified.role === 'dispatcher' ? 'dispatcher' : 'driver',
            adminStopped: false,
            kicked: false,
            scenery,
            sceneryKey: scenery,
            ip: remoteIp,
            connectedAt: new Date().toISOString(),
            lastUpdateAt: Date.now(),
            ws,
            consist: [],
            state: [],
          };

          rooms.join(session);

          const existingPlayers = rooms.getRoomPlayers(session.sceneryKey, session.id).map((p) => ({
            playerId: p.id,
            login: p.login,
            role: p.role,
            consist: p.consist,
            state: p.state,
          }));

          const dispatcherCount = rooms.getDispatcherCount(session.sceneryKey);
          const dState = rooms.getDispatcherState(session.sceneryKey);

          ws.send(
            JSON.stringify({
              type: 'auth_ok',
              playerId: session.id,
              login: session.login,
              muted: session.muted,
              role: session.role,
              scenery: session.sceneryKey,
              dispatcherCount,
              needTrackMap: !rooms.hasTrackMap(session.sceneryKey),
              syncedEvents: dState.events,
              syncedLights: dState.lights,
              players: existingPlayers,
            })
          );

          rooms.broadcast(
            session.sceneryKey,
            {
              type: 'player_joined',
              playerId: session.id,
              login: session.login,
              role: session.role,
            },
            session.id
          );

          rooms.broadcast(session.sceneryKey, {
            type: 'dispatcher_presence',
            count: dispatcherCount,
          });

          console.log(`[ws] + ${session.login} joined "${session.sceneryKey}" (${remoteIp})`);
          return;
        }

        if (msg.type === 'consist') {
          const { accepted, rejected } = rooms.claimConsistVehicles(session.sceneryKey, session.id, msg.vehicles);
          session.consist = accepted;
          if (rejected.length > 0 && ws.readyState === 1) {
            ws.send(
              JSON.stringify({
                type: 'consist_rejected',
                vehicles: rejected,
                reason: `Pojazd zajęty przez innego gracza: ${rejected.join(', ')}`,
              })
            );
          }
          rooms.broadcast(
            session.sceneryKey,
            {
              type: 'player_consist',
              playerId: session.id,
              login: session.login,
              vehicles: session.consist,
            },
            session.id
          );
        } else if (msg.type === 'state') {
          session.state = msg.vehicles;
          session.lastUpdateAt = Date.now();
          rooms.broadcast(
            session.sceneryKey,
            {
              type: 'player_state',
              playerId: session.id,
              t: msg.t,
              vehicles: session.state,
            },
            session.id,
            { droppable: true }
          );
        } else if (msg.type === 'chat') {
          const acc = accounts.findById(session.accountId);
          const isMuted = acc ? Boolean(acc.muted) : Boolean(session.muted);
          session.muted = isMuted;
          if (isMuted) {
            if (ws.readyState === 1) {
              ws.send(
                JSON.stringify({
                  type: 'chat_error',
                  reason: 'Twoje konto jest wyciszone (mute). Możesz tylko odbierać wiadomości.',
                })
              );
            }
            return;
          }
          if (!msg.text) return;
          const time = new Date().toISOString();
          rooms.appendChat(session.sceneryKey, {
            time,
            login: session.login,
            role: session.role,
            text: msg.text,
          });
          rooms.broadcast(session.sceneryKey, {
            type: 'chat',
            playerId: session.id,
            login: session.login,
            role: session.role,
            text: msg.text,
            time,
          });
        } else if (msg.type === 'track_map') {
          rooms.setTrackMap(session.sceneryKey, msg.segments);
        } else if (msg.type === 'track_map_chunk') {
          if (rooms.hasTrackMap(session.sceneryKey)) return;
          if (!pendingTrackChunks || pendingTrackChunks.length !== msg.total) {
            pendingTrackChunks = new Array(msg.total).fill(null);
          }
          pendingTrackChunks[msg.chunk] = msg.segments;
          if (pendingTrackChunks.every((c) => c !== null)) {
            const combined = [];
            for (const part of pendingTrackChunks) {
              for (const seg of part) {
                combined.push(seg);
                if (combined.length >= 50000) break;
              }
              if (combined.length >= 50000) break;
            }
            rooms.setTrackMap(session.sceneryKey, combined);
            pendingTrackChunks = null;
          }
        } else if (msg.type === 'dispatcher_event') {
          if (session.role !== 'dispatcher') return;
          rooms.recordDispatcherEvent(session.sceneryKey, msg.event);
          rooms.broadcast(
            session.sceneryKey,
            {
              type: 'dispatcher_event',
              event: msg.event,
              by: session.login,
            },
            session.id
          );
        } else if (msg.type === 'dispatcher_light') {
          if (session.role !== 'dispatcher') return;
          rooms.recordDispatcherLight(session.sceneryKey, msg.model, msg.index, msg.level);
          rooms.broadcast(
            session.sceneryKey,
            {
              type: 'dispatcher_light',
              model: msg.model,
              index: msg.index,
              level: msg.level,
              by: session.login,
            },
            session.id
          );
        } else if (msg.type === 'radio_call') {
          rooms.broadcast(
            session.sceneryKey,
            {
              type: 'radio_call',
              playerId: session.id,
              login: session.login,
              call: msg.call,
              channel: msg.channel,
              pos: msg.pos,
            },
            session.id
          );
        } else if (msg.type === 'radio_stop') {
          rooms.broadcast(
            session.sceneryKey,
            {
              type: 'radio_stop',
              playerId: session.id,
              login: session.login,
              channel: msg.channel,
              pos: msg.pos,
            },
            session.id
          );
        } else if (msg.type === 'radio_msg') {
          rooms.broadcast(
            session.sceneryKey,
            {
              type: 'radio_msg',
              playerId: session.id,
              login: session.login,
              channel: msg.channel,
              sound: msg.sound,
              pos: msg.pos,
            },
            session.id
          );
        }
      } catch (err) {
        console.error('[ws] Message handling error:', err.message);
      }
    });

    ws.on('close', () => {
      clearTimeout(authTimeout);
      decUnauth();
      if (session) {
        const removed = rooms.leave(session.id);
        if (removed) {
          rooms.broadcast(
            removed.sceneryKey,
            {
              type: 'player_left',
              playerId: removed.id,
              login: removed.login,
            },
            removed.id
          );
          rooms.broadcast(removed.sceneryKey, {
            type: 'dispatcher_presence',
            count: rooms.getDispatcherCount(removed.sceneryKey),
          });
          console.log(`[ws] - ${removed.login} left "${removed.sceneryKey}"`);
        }
        session = null;
      }
    });

    ws.on('error', (err) => {
      console.error('[ws] Socket error:', err.message);
    });
  });

  httpServer.listen(port, host, () => {
    const proto = tlsOptions ? 'wss' : 'ws';
    console.log(`[ws] WebSocket multiplayer server listening on ${proto}://${host}:${port}`);
  });

  return {
    port: () => httpServer.address()?.port ?? port,
    close: (cb) => {
      wss.close(() => {
        httpServer.close(cb);
      });
    },
  };
}
