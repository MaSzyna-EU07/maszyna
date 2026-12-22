import crypto from 'node:crypto';
import { WebSocketServer } from 'ws';
import { normalizeSceneryName } from './rooms.js';

export function createWsServer({ port, accounts, rooms }) {
  const wss = new WebSocketServer({
    port,
    maxPayload: 8 * 1024 * 1024,
  });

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

    const remoteIp =
      req.headers['x-forwarded-for']?.toString().split(',')[0].trim() ||
      req.socket?.remoteAddress ||
      'unknown';

    let session = null;

    // Require auth within 10 seconds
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

    ws.on('message', (raw) => {
      let msg;
      try {
        msg = JSON.parse(raw.toString('utf8'));
      } catch {
        return;
      }
      if (!msg || typeof msg.type !== 'string') return;

      if (msg.type === 'ping') {
        if (ws.readyState === 1) {
          ws.send(JSON.stringify({ type: 'pong', t: msg.t ?? Date.now() }));
        }
        return;
      }

      if (!session) {
        if (msg.type !== 'auth') {
          ws.send(JSON.stringify({ type: 'auth_error', reason: 'Wymagana autoryzacja.' }));
          ws.close(4001, 'Unauthorized');
          return;
        }

        const login = String(msg.login ?? '').trim();
        const password = String(msg.password ?? '');
        const scenery = normalizeSceneryName(msg.scenery ?? '');

        if (!scenery) {
          ws.send(JSON.stringify({ type: 'auth_error', reason: 'Brak nazwy scenerii.' }));
          ws.close(4002, 'Missing scenery');
          return;
        }

        const verified = accounts.verify(login, password);
        if (!verified) {
          ws.send(JSON.stringify({ type: 'auth_error', reason: 'Nieprawidłowy login lub hasło.' }));
          ws.close(4001, 'Invalid credentials');
          return;
        }

        clearTimeout(authTimeout);

        // Kick any existing session for the same login so reconnects work cleanly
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
            syncedEvents: dispatcherCount > 0 ? dState.events : [],
            syncedLights: dispatcherCount > 0 ? dState.lights : {},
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

      // Authenticated messages
      if (msg.type === 'consist' && Array.isArray(msg.vehicles)) {
        session.consist = msg.vehicles.slice(0, 64).map((v) => ({
          name: String(v.name ?? ''),
          basedir: String(v.basedir ?? ''),
          skin: String(v.skin ?? ''),
          typename: String(v.typename ?? ''),
          reversed: Boolean(v.reversed),
          length: Number(v.length ?? 0),
        }));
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
      } else if (msg.type === 'state' && Array.isArray(msg.vehicles)) {
        session.state = msg.vehicles.slice(0, 64);
        session.lastUpdateAt = Date.now();
        rooms.broadcast(
          session.sceneryKey,
          {
            type: 'player_state',
            playerId: session.id,
            t: msg.t ?? Date.now(),
            vehicles: session.state,
          },
          session.id
        );
      } else if (msg.type === 'chat' && typeof msg.text === 'string') {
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
        const text = msg.text.replace(/[\r\n]+/g, ' ').trim().slice(0, 300);
        if (!text) return;
        const time = new Date().toISOString();
        rooms.appendChat(session.sceneryKey, {
          time,
          login: session.login,
          role: session.role,
          text,
        });
        rooms.broadcast(session.sceneryKey, {
          type: 'chat',
          playerId: session.id,
          login: session.login,
          role: session.role,
          text,
          time,
        });
      } else if (msg.type === 'track_map' && Array.isArray(msg.segments)) {
        rooms.setTrackMap(session.sceneryKey, msg.segments);
      } else if (msg.type === 'dispatcher_event' && typeof msg.event === 'string') {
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
      } else if (msg.type === 'dispatcher_light' && typeof msg.model === 'string') {
        if (session.role !== 'dispatcher') return;
        const idx = Number(msg.index ?? 0);
        const level = Number(msg.level ?? 0);
        rooms.recordDispatcherLight(session.sceneryKey, msg.model, idx, level);
        rooms.broadcast(
          session.sceneryKey,
          {
            type: 'dispatcher_light',
            model: msg.model,
            index: idx,
            level,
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
            call: Number(msg.call ?? 3),
            channel: Number(msg.channel ?? 1),
            pos: Array.isArray(msg.pos) ? msg.pos : null,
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
            channel: Number(msg.channel ?? 1),
            pos: Array.isArray(msg.pos) ? msg.pos : null,
          },
          session.id
        );
      } else if (msg.type === 'radio_msg' && typeof msg.sound === 'string') {
        rooms.broadcast(
          session.sceneryKey,
          {
            type: 'radio_msg',
            playerId: session.id,
            login: session.login,
            channel: Number(msg.channel ?? 1),
            sound: msg.sound,
            pos: Array.isArray(msg.pos) ? msg.pos : null,
          },
          session.id
        );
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

  wss.on('listening', () => {
    console.log(`[ws] WebSocket multiplayer server listening on port ${port}`);
  });

  return wss;
}
