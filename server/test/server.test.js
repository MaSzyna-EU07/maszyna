/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import test from 'node:test';
import assert from 'node:assert/strict';
import { WebSocket } from 'ws';
import { validateClientMessage, sanitizeState, isSafeRelativePath } from '../src/protocol.js';
import { RoomManager } from '../src/rooms.js';
import { hashPassword, verifyPassword } from '../src/cryptoUtil.js';
import { createWsServer } from '../src/wsServer.js';

test('isSafeRelativePath rejects traversal and absolute paths', () => {
  assert.equal(isSafeRelativePath('pkp/eu07'), true);
  assert.equal(isSafeRelativePath('../etc/passwd'), false);
  assert.equal(isSafeRelativePath('/etc/passwd'), false);
  assert.equal(isSafeRelativePath('C:\\windows\\win.ini'), false);
  assert.equal(isSafeRelativePath('a\0b'), false);
});

test('validateClientMessage rejects malformed payloads and preserves valid state', () => {
  assert.equal(validateClientMessage('not json'), null);
  assert.equal(validateClientMessage(JSON.stringify({ type: 123 })), null);
  assert.equal(validateClientMessage(JSON.stringify({ type: 'dispatcher_event', event: 42 })), null);
  assert.equal(validateClientMessage(JSON.stringify({ type: 'radio_msg', sound: '../x.wav', pos: [0, 0, 0] })), null);

  const valid = validateClientMessage(
    JSON.stringify({
      type: 'state',
      t: 1000,
      vehicles: [
        {
          name: 'EU07-1',
          track: 't10',
          pos: [10, 0, 20],
          front: [0, 0, 1],
          up: [0, 1, 0],
          left: [1, 0, 0],
          vel: -35.5,
          lights_front: 1025,
          door_left: 85.5,
          extraEvilField: 'drop-me',
        },
      ],
    })
  );
  assert.ok(valid);
  assert.equal(valid.vehicles.length, 1);
  assert.equal(valid.vehicles[0].track, 't10');
  assert.equal(valid.vehicles[0].vel, -35.5);
  assert.equal(valid.vehicles[0].lights_front, 1025);
  assert.equal(valid.vehicles[0].door_left, 85.5);
  assert.equal('extraEvilField' in valid.vehicles[0], false);
});

test('sanitizeState drops entries with non-finite coordinates', () => {
  const res = sanitizeState([
    { pos: [1, 2, null], front: [0, 0, 1], up: [0, 1, 0], left: [1, 0, 0] },
    { pos: [1, 2, 3], front: [0, 0, 1], up: [0, 1, 0], left: [1, 0, 0], vel: 20 },
  ]);
  assert.equal(res.length, 1);
  assert.equal(res[0].vel, 20);
});

test('RoomManager prevents prototype pollution, enforces vehicle ownership, and broadcasts dispatcher leave on kick', () => {
  const rooms = new RoomManager();
  const sent = [];
  const makeWs = (id) => ({
    readyState: 1,
    bufferedAmount: 0,
    send: (msg) => sent.push({ id, msg: JSON.parse(msg) }),
    close: () => {},
    terminate: () => {},
  });

  const disp = { id: 'p1', login: 'Disp', role: 'dispatcher', scenery: 'test.scn', ws: makeWs('p1'), consist: [], state: [] };
  const drv = { id: 'p2', login: 'Drv', role: 'driver', scenery: 'test.scn', ws: makeWs('p2'), consist: [], state: [] };
  rooms.join(disp);
  rooms.join(drv);

  rooms.recordDispatcherLight('test.scn', '__proto__', 0, 1.0, 'Disp');
  const replay = rooms.getDispatcherReplay('test.scn', 0);
  assert.equal(({}).polluted, undefined);
  assert.equal(replay.length, 1);
  assert.equal(replay[0].model, '__proto__');
  assert.equal(replay[0].level, 1);

  const c1 = rooms.claimConsistVehicles('test.scn', 'p1', [{ name: 'EU07-1', basedir: 'pkp', typename: 'eu07' }]);
  const c2 = rooms.claimConsistVehicles('test.scn', 'p2', [{ name: 'EU07-1', basedir: 'pkp', typename: 'eu07' }]);
  assert.equal(c1.accepted.length, 1);
  assert.equal(c2.accepted.length, 0);
  assert.deepEqual(c2.rejected, ['EU07-1']);

  rooms.kickPlayer('p1', 'kicked_by_admin');
  assert.equal(disp.kicked, true);
  assert.ok(sent.some((e) => e.id === 'p2' && e.msg.type === 'dispatcher_presence' && e.msg.count === 0));
});

test('async scrypt hashPassword and verifyPassword work', async () => {
  const hash = await hashPassword('supersecret');
  assert.equal(await verifyPassword('supersecret', hash), true);
  assert.equal(await verifyPassword('wrong', hash), false);
});

function connectAndWait(url) {
  return new Promise((resolve, reject) => {
    const ws = new WebSocket(url);
    const queue = [];
    let waiter = null;
    ws.on('message', (data) => {
      const msg = JSON.parse(data.toString('utf8'));
      if (waiter) {
        const w = waiter;
        waiter = null;
        w(msg);
      } else {
        queue.push(msg);
      }
    });
    ws.nextMsg = (expectedType = null) =>
      new Promise((res, rej) => {
        const timer = setTimeout(() => rej(new Error(`Timeout waiting for ${expectedType || 'message'}`)), 2000);
        const idx = expectedType ? queue.findIndex((m) => m.type === expectedType) : (queue.length > 0 ? 0 : -1);
        if (idx !== -1) {
          clearTimeout(timer);
          res(queue.splice(idx, 1)[0]);
          return;
        }
        const onMsg = (msg) => {
          if (!expectedType || msg.type === expectedType) {
            clearTimeout(timer);
            res(msg);
          } else {
            queue.push(msg);
            waiter = onMsg;
          }
        };
        waiter = onMsg;
      });
    ws.once('open', () => resolve(ws));
    ws.once('error', reject);
  });
}

test('wsServer real socket: login, duplicate auth rejection, consist_rejected, and kick', async () => {
  const accountsMap = new Map([
    ['u1', { id: 'u1', login: 'Alice', email: 'a@example.com', role: 'driver', muted: false }],
    ['u2', { id: 'u2', login: 'Bob', email: 'b@example.com', role: 'driver', muted: false }],
  ]);
  const mockAccounts = {
    findById: (id) => accountsMap.get(id) ?? null,
    verify: async (login, password) => {
      await new Promise((r) => setTimeout(r, 15));
      if (password !== 'pass1234') return null;
      for (const acc of accountsMap.values()) {
        if (acc.login.toLowerCase() === login.toLowerCase()) return acc;
      }
      return null;
    },
  };
  const rooms = new RoomManager();
  const srv = createWsServer({ port: 0, host: '127.0.0.1', accounts: mockAccounts, rooms });
  await new Promise((r) => setTimeout(r, 20));
  const url = `ws://127.0.0.1:${srv.port()}`;

  const ws1 = await connectAndWait(url);
  // Send two auth frames concurrently on the same socket
  ws1.send(JSON.stringify({ type: 'auth', login: 'Alice', password: 'pass1234', scenery: 'test.scn' }));
  ws1.send(JSON.stringify({ type: 'auth', login: 'Alice', password: 'pass1234', scenery: 'test.scn' }));
  const m1 = await ws1.nextMsg('auth_error');
  assert.equal(m1.type, 'auth_error');
  ws1.terminate();

  const wsAlice = await connectAndWait(url);
  wsAlice.send(JSON.stringify({ type: 'auth', login: 'Alice', password: 'pass1234', scenery: 'test.scn' }));
  const aliceOk = await wsAlice.nextMsg('auth_ok');
  assert.equal(aliceOk.type, 'auth_ok');

  const wsBob = await connectAndWait(url);
  wsBob.send(JSON.stringify({ type: 'auth', login: 'Bob', password: 'pass1234', scenery: 'test.scn' }));
  const bobOk = await wsBob.nextMsg('auth_ok');
  assert.equal(bobOk.type, 'auth_ok');

  wsAlice.send(JSON.stringify({ type: 'consist', vehicles: [{ name: 'EU07-1', basedir: 'pkp', typename: 'eu07' }] }));
  await wsBob.nextMsg('player_consist');

  wsBob.send(JSON.stringify({ type: 'consist', vehicles: [{ name: 'EU07-1', basedir: 'pkp', typename: 'eu07' }] }));
  const rejectedMsg = await wsBob.nextMsg('consist_rejected');
  assert.equal(rejectedMsg.type, 'consist_rejected');
  assert.deepEqual(rejectedMsg.vehicles, ['EU07-1']);

  rooms.kickPlayer(bobOk.playerId, 'kicked_by_admin', 'Test kick');
  const kickedMsg = await wsBob.nextMsg('kicked');
  assert.deepEqual(kickedMsg, { type: 'kicked', code: 'kicked_by_admin', reason: 'Test kick' });

  wsAlice.terminate();
  wsBob.terminate();
  await new Promise((r) => srv.close(r));
});
