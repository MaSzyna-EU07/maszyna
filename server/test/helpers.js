/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import { setTimeout as delay } from 'node:timers/promises';
import { WebSocket } from 'ws';
import { RoomManager } from '../src/rooms.js';
import { createWsServer } from '../src/wsServer.js';

export const PASSWORD = 'pass1234';

export function openClient(url, options = {}) {
  const ws = new WebSocket(url, options);
  const inbox = [];
  ws.inbox = inbox;
  ws.on('message', (data) => inbox.push(JSON.parse(data.toString('utf8'))));
  ws.closed = new Promise((resolve) => {
    ws.once('close', (code) => resolve(code));
  });
  ws.next = async (type, timeoutMs = 2000) => {
    const deadline = Date.now() + timeoutMs;
    while (Date.now() < deadline) {
      const idx = inbox.findIndex((m) => m.type === type);
      if (idx !== -1) return inbox.splice(idx, 1)[0];
      await delay(5);
    }
    throw new Error(`Timeout waiting for ${type}`);
  };
  return new Promise((resolve, reject) => {
    ws.once('open', () => resolve(ws));
    ws.once('error', reject);
  });
}

// A server on a free port of the loopback with accounts in memory.
export async function startServer(options = {}) {
  const accountsMap = new Map([
    ['u1', { id: 'u1', login: 'Alice', email: 'a@example.com', role: 'driver', muted: false }],
    ['u2', { id: 'u2', login: 'Bob', email: 'b@example.com', role: 'driver', muted: false }],
    ['u3', { id: 'u3', login: 'Disp', email: 'd@example.com', role: 'dispatcher', muted: false }],
    ['u4', { id: 'u4', login: 'Carol', email: 'c@example.com', role: 'driver', muted: false }],
    ['u5', { id: 'u5', login: 'Dave', email: 'e@example.com', role: 'driver', muted: false }],
  ]);
  const accounts = {
    findById: (id) => accountsMap.get(id) ?? null,
    list: () => [...accountsMap.values()],
    verify: async (login, password) => {
      await delay(5);
      if (password !== PASSWORD) return null;
      return [...accountsMap.values()].find((acc) => acc.login.toLowerCase() === login.toLowerCase()) ?? null;
    },
    update: async (id, fields) => {
      const acc = accountsMap.get(id);
      if (!acc) return null;
      if (fields.muted !== undefined) acc.muted = Boolean(fields.muted);
      return { ...acc };
    },
  };
  const rooms = new RoomManager();
  const srv = createWsServer({ port: 0, host: '127.0.0.1', accounts, rooms, ...options });
  while (!srv.port()) await delay(5);
  return { srv, rooms, accounts, url: `ws://127.0.0.1:${srv.port()}` };
}

export async function login(url, name, extra = {}, options = {}) {
  const ws = await openClient(url, options);
  ws.send(JSON.stringify({ type: 'auth', login: name, password: PASSWORD, scenery: 'test.scn', ...extra }));
  ws.ok = await ws.next('auth_ok');
  return ws;
}

export async function stopServer(srv, ...clients) {
  for (const ws of clients) ws.terminate();
  await new Promise((resolve) => {
    srv.close(resolve);
  });
}
