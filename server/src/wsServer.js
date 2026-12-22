import http from 'node:http';
import https from 'node:https';
import crypto from 'node:crypto';
import { WebSocketServer } from 'ws';
import { normalizeSceneryName } from './rooms.js';
import { validateClientMessage } from './protocol.js';
import { readServerAsset } from './assets.js';

const MAX_AUTH_ATTEMPTS_PER_MIN = 10;
const MAX_MESSAGES_PER_SEC = 80;
const ASSET_CHUNK_BYTES = 192 * 1024;

export function createWsServer({ port, host = '0.0.0.0', tlsOptions = null, accounts, rooms }) {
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

  const authAttempts = new Map(); // ip -> { count, resetAt }
  const pendingAssetRelays = new Map(); // requestId -> { requesterId, expiresAt }

  function checkAuthRateLimit(ip) {
    const now = Date.now();
    let entry = authAttempts.get(ip);
    if (!entry || now > entry.resetAt) {
      entry = { count: 0, resetAt: now + 60000 };
      authAttempts.set(ip, entry);
    }
    entry.count++;
    if (authAttempts.size > 5000) {
      for (const [k, v] of authAttempts.entries()) {
        if (now > v.resetAt) authAttempts.delete(k);
      }
    }
    return entry.count <= MAX_AUTH_ATTEMPTS_PER_MIN;
  }

  function sendChunksToWs(ws, virtualPath, buf) {
    const total = Math.max(1, Math.ceil(buf.length / ASSET_CHUNK_BYTES));
    for (let i = 0; i < total; i++) {
      if (ws.readyState !== 1) break;
      const slice = buf.subarray(i * ASSET_CHUNK_BYTES, (i + 1) * ASSET_CHUNK_BYTES);
      ws.send(
        JSON.stringify({
          type: 'asset_chunk',
          path: virtualPath,
          chunk: i,
          total,
          data: slice.toString('base64'),
        })
      );
    }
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
    ws.isAlive = true;
    ws.on('pong', () => {
      ws.isAlive = true;
    });

    const remoteIp = req.socket?.remoteAddress || 'unknown';
    let session = null;
    let msgWindowStart = Date.now();
    let msgCount = 0;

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
        }
        msgCount++;
        if (msgCount > MAX_MESSAGES_PER_SEC) {
          ws.close(4008, 'Rate limit exceeded');
          return;
        }

        const msg = validateClientMessage(raw);
        if (!msg) return;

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

          if (!checkAuthRateLimit(remoteIp)) {
            ws.send(JSON.stringify({ type: 'auth_error', reason: 'Zbyt wiele prób logowania. Spróbuj za minutę.' }));
            ws.close(4001, 'Rate limited');
            return;
          }

          const scenery = normalizeSceneryName(msg.scenery);
          if (!scenery) {
            ws.send(JSON.stringify({ type: 'auth_error', reason: 'Brak nazwy scenerii.' }));
            ws.close(4002, 'Missing scenery');
            return;
          }

          const capacity = rooms.canJoin(scenery);
          if (!capacity.ok) {
            ws.send(JSON.stringify({ type: 'auth_error', reason: capacity.reason }));
            ws.close(4002, 'Room limit reached');
            return;
          }

          const verified = await accounts.verify(msg.login, msg.password);
          if (ws.readyState !== 1) return;
          if (!verified) {
            ws.send(JSON.stringify({ type: 'auth_error', reason: 'Nieprawidłowy login lub hasło.' }));
            ws.close(4001, 'Invalid credentials');
            return;
          }

          clearTimeout(authTimeout);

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
          session.consist = rooms.claimConsistVehicles(session.sceneryKey, session.id, msg.vehicles);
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
        } else if (msg.type === 'asset_get') {
          const buf = readServerAsset(msg.path);
          if (buf) {
            sendChunksToWs(ws, msg.path, buf);
            return;
          }
          const owner = rooms.findVehicleOwnerInRoom(session.sceneryKey, msg.path);
          if (owner && owner.id !== session.id && owner.ws.readyState === 1) {
            const requestId = crypto.randomUUID();
            pendingAssetRelays.set(requestId, {
              requesterId: session.id,
              expiresAt: Date.now() + 15000,
            });
            owner.ws.send(JSON.stringify({ type: 'asset_request', requestId, path: msg.path }));
            return;
          }
          if (ws.readyState === 1) {
            ws.send(JSON.stringify({ type: 'asset_error', path: msg.path, reason: 'Asset not found' }));
          }
        } else if (msg.type === 'asset_upload') {
          const relay = pendingAssetRelays.get(msg.requestId);
          if (!relay || Date.now() > relay.expiresAt) {
            pendingAssetRelays.delete(msg.requestId);
            return;
          }
          const target = rooms.players.get(relay.requesterId);
          if (target && target.ws.readyState === 1) {
            target.ws.send(
              JSON.stringify({
                type: 'asset_chunk',
                path: msg.path,
                chunk: msg.chunk,
                total: msg.total,
                data: msg.data,
              })
            );
          }
          if (msg.chunk + 1 >= msg.total) {
            pendingAssetRelays.delete(msg.requestId);
          }
        }
      } catch (err) {
        console.error('[ws] Message handling error:', err.message);
      }
    });

    ws.on('close', () => {
      clearTimeout(authTimeout);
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
    close: (cb) => {
      wss.close(() => {
        httpServer.close(cb);
      });
    },
  };
}
