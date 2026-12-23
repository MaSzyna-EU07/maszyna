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
import { once } from 'node:events';
import { setTimeout as delay } from 'node:timers/promises';
import { WebSocket } from 'ws';
import { validateClientMessage } from '../src/protocol.js';
import { RoomManager } from '../src/rooms.js';
import { createWsServer } from '../src/wsServer.js';
import { createAdminServer } from '../src/adminServer.js';

const PASSWORD = 'pass1234';

function stateWithAxles(axles) {
  const msg = validateClientMessage(
    JSON.stringify({
      type: 'state',
      t: 1,
      vehicles: [{ name: 'EU07-1', track: 't1', pos: [0, 0, 0], front: [0, 0, 1], up: [0, 1, 0], left: [1, 0, 0], axles }],
    })
  );
  assert.equal(msg.vehicles.length, 1, 'the vehicle stays whatever its axles');
  return msg.vehicles[0].axles;
}

test('state: axles are passed on when valid and dropped, without the vehicle, when not', () => {
  const front = { track: 't1', path: 0, dist: 12.5, dir: 1 };
  const rear = { track: 't0', path: 7, dist: 99999, dir: -1 };
  assert.deepEqual(stateWithAxles([front, rear]), [front, rear]);
  assert.deepEqual(stateWithAxles([{ ...front, extra: 1 }, rear]), [front, rear]);

  assert.equal(stateWithAxles(undefined), undefined);
  assert.equal(stateWithAxles([front]), undefined);
  assert.equal(stateWithAxles([front, rear, rear]), undefined);
  assert.equal(stateWithAxles([front, { ...rear, path: 8 }]), undefined);
  assert.equal(stateWithAxles([front, { ...rear, path: 1.5 }]), undefined);
  assert.equal(stateWithAxles([front, { ...rear, dist: -1 }]), undefined);
  assert.equal(stateWithAxles([front, { ...rear, dist: 100001 }]), undefined);
  assert.equal(stateWithAxles([front, { ...rear, dir: 0 }]), undefined);
  assert.equal(stateWithAxles([front, { ...rear, track: 5 }]), undefined);
  assert.equal(stateWithAxles([front, { ...rear, track: 'x'.repeat(257) }]), undefined);
  assert.equal(stateWithAxles([front, null]), undefined);
});

test('dispatcher_light: only the light indices 0..7 pass', () => {
  const light = (index) => validateClientMessage(JSON.stringify({ type: 'dispatcher_light', model: 'sig', index, level: 1 }));
  assert.equal(light(0).index, 0);
  assert.equal(light(7).index, 7);
  for (const bad of [-1, -20, 8, 1000, 2.5, '3', null]) {
    assert.equal(light(bad), null, `index ${bad}`);
  }
});

test("dispatcher_event: a name with '%' is rejected", () => {
  const ev = (event) => validateClientMessage(JSON.stringify({ type: 'dispatcher_event', event }));
  assert.equal(ev('zwr_1+').event, 'zwr_1+');
  assert.equal(ev('zwr_1+%EU07-1'), null);
  assert.equal(ev('%'), null);
});

test('auth: last_seq is an integer from 0, 0 when missing or wrong; track_map is not taken any more', () => {
  const auth = (extra) =>
    validateClientMessage(JSON.stringify({ type: 'auth', login: 'a', password: 'b', scenery: 'c.scn', ...extra }));
  assert.equal(auth({}).lastSeq, 0);
  assert.equal(auth({ last_seq: 42 }).lastSeq, 42);
  assert.equal(auth({ last_seq: -1 }).lastSeq, 0);
  assert.equal(auth({ last_seq: 1.5 }).lastSeq, 0);
  assert.equal(auth({ last_seq: '7' }).lastSeq, 0);
  assert.equal(validateClientMessage(JSON.stringify({ type: 'track_map', segments: [[0, 0, 1, 1]] })), null);
});

function makeSession(id, role = 'driver') {
  return {
    id,
    login: id,
    role,
    scenery: 'test.scn',
    consist: [],
    state: [],
    ws: { readyState: 1, bufferedAmount: 0, send: () => {}, close: () => {}, terminate: () => {} },
  };
}

test('RoomManager numbers dispatcher changes and replays those after last_seq', () => {
  const rooms = new RoomManager();
  rooms.join(makeSession('d', 'dispatcher'));
  assert.equal(rooms.recordDispatcherEvent('test.scn', 'ev1', 'd'), 1);
  assert.equal(rooms.recordDispatcherLight('test.scn', 'sig', 2, 1, 'd'), 2);
  assert.equal(rooms.recordDispatcherEvent('test.scn', 'ev1', 'd'), 3);
  assert.equal(rooms.recordDispatcherLight('test.scn', 'sig', 2, 0.5, 'd'), 4);

  // events are a log (the same name twice stays twice); a light keeps only its latest level
  assert.deepEqual(
    rooms.getDispatcherReplay('test.scn', 0).map((m) => [m.type, m.seq]),
    [
      ['dispatcher_event', 1],
      ['dispatcher_event', 3],
      ['dispatcher_light', 4],
    ]
  );
  assert.deepEqual(rooms.getDispatcherReplay('test.scn', 1).map((m) => m.seq), [3, 4]);
  assert.deepEqual(rooms.getDispatcherReplay('test.scn', 4), []);
  const light = rooms.getDispatcherReplay('test.scn', 3)[0];
  assert.deepEqual(light, { type: 'dispatcher_light', model: 'sig', index: 2, level: 0.5, by: 'd', seq: 4 });

  // a last_seq above anything given (the server restarted) gets everything
  assert.equal(rooms.getDispatcherReplay('test.scn', 1000).length, 3);
  assert.equal(rooms.recordDispatcherEvent('nope.scn', 'ev1', 'd'), null);
});

test('RoomManager sends everything when the log no longer reaches back to last_seq + 1', () => {
  const rooms = new RoomManager();
  rooms.join(makeSession('d', 'dispatcher'));
  rooms.recordDispatcherLight('test.scn', 'sig', 0, 1, 'd'); // seq 1
  for (let i = 0; i < 4100; i++) {
    rooms.recordDispatcherEvent('test.scn', `ev${i}`, 'd'); // seq 2..4101; 2..5 fall out of the log
  }
  const fromTrimmed = rooms.getDispatcherReplay('test.scn', 3);
  assert.equal(fromTrimmed.length, 4097);
  assert.equal(fromTrimmed[0].seq, 1);
  assert.equal(fromTrimmed[1].seq, 6);

  const fromLogged = rooms.getDispatcherReplay('test.scn', 10);
  assert.equal(fromLogged.length, 4091);
  assert.equal(fromLogged[0].seq, 11);
});

test('RoomManager: a room made again numbers on above what it gave before', () => {
  const rooms = new RoomManager();
  rooms.join(makeSession('d', 'dispatcher'));
  assert.equal(rooms.recordDispatcherEvent('test.scn', 'ev1', 'd'), 1);
  rooms.leave('d');
  rooms.join(makeSession('d2', 'dispatcher'));
  assert.equal(rooms.recordDispatcherEvent('test.scn', 'ev1', 'd2'), 2);
  assert.deepEqual(rooms.getDispatcherReplay('test.scn', 1).map((m) => m.seq), [2]);
});

function openClient(url, options = {}) {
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

async function startServer() {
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
  const srv = createWsServer({ port: 0, host: '127.0.0.1', accounts, rooms });
  while (!srv.port()) await delay(5);
  return { srv, rooms, accounts, url: `ws://127.0.0.1:${srv.port()}` };
}

async function login(url, name, extra = {}, options = {}) {
  const ws = await openClient(url, options);
  ws.send(JSON.stringify({ type: 'auth', login: name, password: PASSWORD, scenery: 'test.scn', ...extra }));
  ws.ok = await ws.next('auth_ok');
  return ws;
}

test('wsServer limits the connections that have not logged in per address', async () => {
  const { srv, url } = await startServer();
  const pending = [];
  for (let i = 0; i < 8; i++) {
    pending.push(await openClient(url));
  }
  const refused = await openClient(url);
  assert.equal(await refused.closed, 4008);

  // another address still gets in
  const other = await login(url, 'Alice', {}, { localAddress: '127.0.0.2' });
  assert.equal(other.ok.login, 'Alice');

  for (const ws of [...pending, other]) ws.terminate();
  await new Promise((r) => srv.close(r));
});

test('wsServer locks failed logins per account and address together', async () => {
  const { srv, url } = await startServer();
  for (let i = 0; i < 5; i++) {
    const ws = await openClient(url);
    ws.send(JSON.stringify({ type: 'auth', login: 'Alice', password: 'wrong', scenery: 'test.scn' }));
    assert.equal((await ws.next('auth_error')).reason, 'Nieprawidłowy login lub hasło.');
    ws.terminate();
  }

  const locked = await openClient(url);
  locked.send(JSON.stringify({ type: 'auth', login: 'Alice', password: PASSWORD, scenery: 'test.scn' }));
  assert.equal((await locked.next('auth_error')).reason, 'Konto tymczasowo zablokowane po błędnych próbach.');
  locked.terminate();

  // the owner, with the right password from another address, is not locked out
  const owner = await login(url, 'Alice', {}, { localAddress: '127.0.0.2' });
  assert.equal(owner.ok.login, 'Alice');
  owner.terminate();
  await new Promise((r) => srv.close(r));
});

test('wsServer answers a message over its budget, and keeps an over-budget consist for later', async () => {
  const { srv, url } = await startServer();
  const alice = await login(url, 'Alice');
  const bob = await login(url, 'Bob');

  for (let i = 0; i < 7; i++) {
    alice.send(JSON.stringify({ type: 'chat', text: `hello ${i}` }));
  }
  assert.deepEqual(await alice.next('rejected'), { type: 'rejected', what: 'chat', reason: 'rate' });

  const consist = (name) => ({ type: 'consist', vehicles: [{ name, basedir: 'pkp', typename: 'eu07' }] });
  alice.send(JSON.stringify(consist('c1')));
  alice.send(JSON.stringify(consist('c2')));
  alice.send(JSON.stringify(consist('c3')));
  alice.send(JSON.stringify(consist('c4')));
  assert.equal((await bob.next('player_consist')).vehicles[0].name, 'c1');
  assert.equal((await bob.next('player_consist')).vehicles[0].name, 'c2');
  // c3 was replaced by c4 while waiting; c4 comes once the next second allows it
  assert.equal((await bob.next('player_consist', 2500)).vehicles[0].name, 'c4');

  await delay(50);
  assert.equal(alice.inbox.filter((m) => m.type === 'rejected').length, 0, 'told once per type and second');
  assert.equal(bob.inbox.filter((m) => m.type === 'player_consist').length, 0);

  alice.terminate();
  bob.terminate();
  await new Promise((r) => srv.close(r));
});

test('wsServer numbers dispatcher changes and replays them after last_seq on login', async () => {
  const { srv, url } = await startServer();
  const disp = await login(url, 'Disp');
  const bob = await login(url, 'Bob');

  disp.send(JSON.stringify({ type: 'dispatcher_event', event: 'ev1' }));
  disp.send(JSON.stringify({ type: 'dispatcher_event', event: 'ev2' }));
  disp.send(JSON.stringify({ type: 'dispatcher_light', model: 'sig', index: 3, level: 1 }));
  disp.send(JSON.stringify({ type: 'dispatcher_light', model: 'sig', index: 8, level: 1 }));
  disp.send(JSON.stringify({ type: 'dispatcher_event', event: 'ev3%Bob' }));
  assert.deepEqual(await bob.next('dispatcher_event'), { type: 'dispatcher_event', event: 'ev1', by: 'Disp', seq: 1 });
  assert.equal((await bob.next('dispatcher_event')).seq, 2);
  assert.deepEqual(await bob.next('dispatcher_light'), {
    type: 'dispatcher_light',
    model: 'sig',
    index: 3,
    level: 1,
    by: 'Disp',
    seq: 3,
  });

  const carol = await login(url, 'Carol', { last_seq: 2 });
  assert.equal('syncedEvents' in carol.ok, false);
  assert.equal((await carol.next('dispatcher_light')).seq, 3);

  const dave = await login(url, 'Dave');
  await delay(100);
  assert.deepEqual(
    dave.inbox.filter((m) => m.type.startsWith('dispatcher_') && m.seq).map((m) => [m.type, m.seq]),
    [
      ['dispatcher_event', 1],
      ['dispatcher_event', 2],
      ['dispatcher_light', 3],
    ]
  );
  assert.equal(carol.inbox.filter((m) => m.type === 'dispatcher_event').length, 0);
  assert.equal(bob.inbox.filter((m) => m.type.startsWith('dispatcher_') && m.seq).length, 0, 'index 8 and % refused');

  for (const ws of [disp, bob, carol, dave]) ws.terminate();
  await new Promise((r) => srv.close(r));
});

test("a changed player password ends that player's sessions", async () => {
  const { srv, rooms, accounts, url } = await startServer();
  const admins = { verify: async () => ({ id: 'a1', login: 'admin' }) };
  const admin = createAdminServer({ port: 0, host: '127.0.0.1', wsPort: 0, accounts, admins, rooms, startedAt: Date.now() });
  if (!admin.listening) await once(admin, 'listening');
  const base = `http://127.0.0.1:${admin.address().port}`;

  const loginRes = await fetch(`${base}/api/admin/login`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ login: 'admin', password: 'whatever' }),
  });
  const cookie = loginRes.headers.get('set-cookie').split(';')[0];
  const patch = (body) =>
    fetch(`${base}/api/accounts/u1`, {
      method: 'PATCH',
      headers: { 'Content-Type': 'application/json', Cookie: cookie },
      body: JSON.stringify(body),
    });

  const alice = await login(url, 'Alice');

  assert.equal((await patch({ muted: true, password: '' })).status, 200);
  assert.equal((await alice.next('mute_status')).muted, true);
  assert.equal(alice.inbox.some((m) => m.type === 'kicked'), false);

  assert.equal((await patch({ password: 'newpass1' })).status, 200);
  assert.equal((await alice.next('kicked')).type, 'kicked');
  assert.equal(await alice.closed, 4003);
  assert.equal(rooms.findByAccountId('u1').length, 0);

  admin.closeAllConnections?.();
  await new Promise((r) => admin.close(r));
  await new Promise((r) => srv.close(r));
});
