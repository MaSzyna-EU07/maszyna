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
import { execFileSync } from 'node:child_process';
import { once } from 'node:events';
import fs from 'node:fs';
import net from 'node:net';
import os from 'node:os';
import path from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import tls from 'node:tls';
import { AccountStore } from '../src/accounts.js';
import { AdminStore } from '../src/admins.js';
import { checkPassword, checkPlayerLogin, UserError } from '../src/credentials.js';
import { HashingBusyError, hashPassword } from '../src/cryptoUtil.js';
import { loadJsonList, saveJsonList } from '../src/jsonStore.js';
import {
  CRITICAL_WATERMARK_BYTES,
  HIGH_WATERMARK_BYTES,
  LOGIN_LIMITS,
  MAX_COORDINATE,
  MAX_CONCURRENT_HASHES,
  MAX_MESSAGE_BYTES,
  MAX_VEHICLES_PER_ROOM,
  MAX_WAITING_HASHES,
  SOCKETS,
} from '../src/limits.js';
import { MovementGuard } from '../src/movement.js';
import { addressKey, clientAddress, tlsFromEnvironment } from '../src/net.js';
import { isSafeRelativePath, sanitizeConsist, validateClientMessage } from '../src/protocol.js';
import { LoginGuard, RateLimiter } from '../src/rateLimiter.js';
import { normalizeSceneryName, RoomManager, sendBounded } from '../src/rooms.js';
import { cleanChat, cleanText, logSafe } from '../src/text.js';
import { login, openClient, PASSWORD, startServer, stopServer } from './helpers.js';

function tempDir(t) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'eu07-mp-'));
  t.after(() => fs.rmSync(dir, { recursive: true, force: true }));
  return dir;
}

function vehicle(name, x, vel = 0) {
  return { name, track: '', pos: [x, 0, 0], front: [1, 0, 0], up: [0, 1, 0], left: [0, 0, 1], vel };
}

const send = (ws, message) => ws.send(JSON.stringify(message));
const consist = (...names) => ({
  type: 'consist',
  vehicles: names.map((name) => ({ name, basedir: 'pkp', typename: 'eu07', length: 16 })),
});
const state = (...vehicles) => ({ type: 'state', t: 1, vehicles });

// --- what a message may hold ---

test('paths: nothing that leaves the folder, opens a device or hides characters', () => {
  for (const good of ['pkp/eu07_v1', 'pkp\\eu07', 'Radio/gotów do odjazdu.wav', 'console', 'com10', 'a..b/c', '#skin']) {
    assert.equal(isSafeRelativePath(good), true, good);
  }
  const bad = [
    '', '/a', '\\a', 'a//b', 'a/', '.', '..', 'a/../b', 'a\\..\\b', '.. /b', '... /b', 'a /b', 'a./b', 'c:a', 'a:b', 'a|b', 'a*',
    'CON', 'a/nul', 'aux.fiz', 'Com1.txt', 'lpt9', 'COM¹', 'con .x', 'conin$', 'a\nb', 'a\u007fb', 'a\u202Eb', 'a\u200Bb', 'a\ud800',
    'x'.repeat(257), 'ż'.repeat(129), null, 5, ['a'],
  ];
  for (const name of bad) assert.equal(isSafeRelativePath(name), false, JSON.stringify(name));
});

test('strings that came from outside: control characters, bidi, lone surrogates, length in bytes', () => {
  assert.equal(cleanText('a\u0000b\u202Ec\u200Bd\r\n'), 'abcd');
  assert.equal(cleanText('\ud800x').isWellFormed(), true);
  assert.equal(Buffer.byteLength(cleanText('ż'.repeat(300))), 256);
  assert.equal(cleanText({ toString: () => 'x' }), '');
  assert.equal(cleanChat('hi\n\n[Dyżurny]   Jan:\u2028 stop'), 'hi [Dyżurny] Jan: stop');
  assert.ok(Buffer.byteLength(cleanChat('ż'.repeat(300))) <= 512, 'the game drops a longer text');
  assert.equal(cleanChat(`a${'\u0301'.repeat(50)}`).length, 3);
  assert.equal(logSafe('x\r\n[ws] + admin joined\u001b[31m'), 'x [ws] + admin joined[31m');
});

test('a name with a lone surrogate, which the game refuses the whole message for, is made whole', () => {
  const [v] = sanitizeConsist([{ name: 'a\ud800', basedir: 'pkp', typename: 'eu07', skin: '\udfff' }]);
  assert.equal(v.name.isWellFormed(), true);
  assert.equal(v.skin, '');
  assert.equal(validateClientMessage('{"type":"dispatcher_event","event":"a\\ud800"}'), null);
});

test('numbers: positions beyond the scenery, NaN, infinities and overlong axes are refused', () => {
  const withPos = (pos, front = [1, 0, 0]) =>
    validateClientMessage(JSON.stringify(state({ ...vehicle('a', 0), pos, front }))).vehicles.length;
  assert.equal(withPos([1, 2, 3]), 1);
  assert.equal(withPos([MAX_COORDINATE * 2, 0, 0]), 0);
  assert.equal(withPos([1e308, 0, 0]), 0);
  assert.equal(withPos([null, 0, 0]), 0);
  assert.equal(withPos([0, 0, 0], [1e200, 0, 0]), 0);
  const huge = validateClientMessage('{"type":"state","t":1e999,"vehicles":[{"pos":[1e999,0,0]}]}');
  assert.equal(huge.vehicles.length, 0);
});

test('nesting and special keys neither break nor pollute the validator', () => {
  const deep = '['.repeat(100000);
  assert.equal(validateClientMessage(deep), null);
  assert.equal(validateClientMessage(`{"type":"consist","vehicles":${deep}${']'.repeat(100000)}}`).vehicles.length, 0);
  validateClientMessage('{"type":"consist","__proto__":{"polluted":1},"vehicles":[{"__proto__":{"polluted":1},"constructor":1}]}');
  assert.equal({}.polluted, undefined);
  for (const type of ['__proto__', 'constructor', 'toString']) {
    assert.equal(validateClientMessage(JSON.stringify({ type })), null);
  }
});

test('scenery names: no line of the log, no path', () => {
  assert.equal(normalizeSceneryName('scenery\\Baltyk.scn'), 'baltyk.scn');
  assert.equal(normalizeSceneryName('$próba 2.scn'), '$próba 2.scn');
  for (const bad of ['a\n[ws] + admin joined', '..', 'a/..', 'x\u202Ey', '   ', 'y'.repeat(300)]) {
    assert.equal(normalizeSceneryName(bad), '', JSON.stringify(bad));
  }
});

// --- accounts ---

test('logins: reserved, invisible and look-alike names are refused', async (t) => {
  assert.equal(checkPlayerLogin(' Żółw_01 '), 'Żółw_01');
  for (const bad of ['SYSTEM', 'syst\u200Bem', 'Sys.tem', 'SERWER', 'Dyżurny ruchu', '[Dyżurny] Jan', 'Аlice', 'a\u202Eb', '-x-', '<b>x</b>']) {
    assert.throws(() => checkPlayerLogin(bad), UserError, bad);
  }
  const store = new AccountStore(tempDir(t));
  await store.create({ email: 'a@example.com', login: 'Paweł01', password: 'dobre-haslo' });
  for (const twin of ['paweł01', 'Pawel01', 'Pawe1.O1', 'Paweł 01']) {
    await assert.rejects(store.create({ email: 'b@example.com', login: twin, password: 'dobre-haslo' }), UserError, twin);
  }
});

test('passwords: length, variety and not the login', () => {
  assert.equal(checkPassword('dobre-haslo', 'Jan', 8), 'dobre-haslo');
  for (const bad of ['krotkie', 'aaaaaaaaaaaa', 'xAlice123x', 'x1'.repeat(200), undefined]) {
    assert.throws(() => checkPassword(bad, 'alice', 8), UserError);
  }
});

test('the first administrator needs a long password, given by the owner', async (t) => {
  const store = new AdminStore(tempDir(t));
  await assert.rejects(store.ensureInitialAdmin({}));
  await assert.rejects(store.ensureInitialAdmin({ ADMIN_PASS: 'short-one' }));
  assert.equal(store.admins.size, 0);
  await store.ensureInitialAdmin({ ADMIN_PASS: 'a long enough one' });
  assert.equal((await store.verify('ADMIN', 'a long enough one')).login, 'admin');
  assert.equal(await store.verify('admin', 'another long one'), null);
});

test('accounts: two made at once, a half-wrong change and a password changed during a login', async (t) => {
  const store = new AccountStore(tempDir(t));
  const make = (email) => store.create({ email, login: 'Jan', password: 'dobre-haslo' });
  const made = await Promise.allSettled([make('a@example.com'), make('b@example.com')]);
  assert.deepEqual(made.map((r) => r.status).sort(), ['fulfilled', 'rejected']);

  const { id, email } = store.list()[0];
  await assert.rejects(store.update(id, { email: 'new@example.com', login: 'SYSTEM' }), UserError);
  assert.equal(store.findById(id).email, email, 'nothing changed');

  const { passwordHash: old } = store.findById(id);
  await store.update(id, { password: 'nowe-haslo' });
  const { passwordHash: changed } = store.findById(id);
  store.findById(id).passwordHash = old;
  const oldPassword = store.verify('Jan', 'dobre-haslo');
  store.findById(id).passwordHash = changed; // while the old one is being checked
  assert.equal(await oldPassword, null);
  assert.equal((await store.verify('Jan', 'nowe-haslo')).id, id);
});

test('the files of the accounts: whole or not at all, and only for the user of the server', (t) => {
  const file = path.join(tempDir(t), 'data', 'accounts.json');
  assert.equal(loadJsonList(file), null);
  saveJsonList(file, [{ id: 1 }]);
  saveJsonList(file, [{ id: 2 }]);
  assert.deepEqual(loadJsonList(file), [{ id: 2 }]);
  assert.deepEqual(fs.readdirSync(path.dirname(file)), ['accounts.json']);
  if (process.platform !== 'win32') {
    assert.equal(fs.statSync(file).mode & 0o777, 0o600);
    fs.chmodSync(file, 0o644);
    loadJsonList(file);
    assert.equal(fs.statSync(file).mode & 0o777, 0o600);
  }
  fs.writeFileSync(file, '[{');
  assert.throws(() => loadJsonList(file), /Damaged accounts.json/);
});

test('scrypt: only so many at once and waiting, the rest refused', async () => {
  const all = MAX_CONCURRENT_HASHES + MAX_WAITING_HASHES;
  const results = await Promise.allSettled(Array.from({ length: all + 5 }, () => hashPassword('x')));
  assert.equal(results.filter((r) => r.status === 'fulfilled').length, all);
  assert.ok(results.filter((r) => r.status === 'rejected').every((r) => r.reason instanceof HashingBusyError));
  assert.ok(await hashPassword('x'), 'free again');
});

test('guessing from many addresses locks the account for new ones, not for the usual one of its owner', () => {
  const guard = new LoginGuard(LOGIN_LIMITS);
  guard.begin('Alice', 'home');
  guard.succeeded('Alice', 'home');
  const { limit } = LOGIN_LIMITS.failsPerAccount;
  for (let i = 0; i < limit; i++) assert.equal(guard.begin('alice', `bot${i}`), null);
  assert.equal(guard.begin('ALICE ', 'another bot'), 'account');
  assert.equal(guard.begin('Alice', 'home'), null);
  assert.equal(guard.begin('Bob', 'another bot'), null);
  // the same for a login that doesn't exist, so that the lock doesn't tell which do
  for (let i = 0; i < limit; i++) guard.begin('nobody', `bot${i}`);
  assert.equal(guard.begin('nobody', 'another bot'), 'account');
});

test('one address: attempts at once count, and an address has a limit for all the logins', () => {
  const guard = new LoginGuard(LOGIN_LIMITS);
  const pair = LOGIN_LIMITS.failsPerAccountAndAddress.limit;
  for (let i = 0; i < pair; i++) assert.equal(guard.begin('alice', 'a'), null, 'none has ended yet');
  assert.equal(guard.begin('alice', 'a'), 'account');
  for (let i = pair + 1; i < LOGIN_LIMITS.attemptsPerAddress.limit; i++) assert.equal(guard.begin(`user${i}`, 'a'), null);
  assert.equal(guard.begin('one more', 'a'), 'address');
});

test('the memory of the limits is bounded', () => {
  const limiter = new RateLimiter({ limit: 1, windowMs: 60000 });
  for (let i = 0; i < 25000; i++) limiter.take(`key${i}`);
  assert.ok(limiter.windows.size <= 20000);
});

// --- addresses, TLS ---

test('addresses: IPv6 by /64, X-Forwarded-For only from a trusted proxy and only its last entry', () => {
  assert.equal(addressKey('::ffff:192.0.2.7'), '192.0.2.7');
  assert.equal(addressKey('2001:db8:0:1::5'), addressKey('2001:db8::1:ffff:1:2:3'));
  assert.notEqual(addressKey('2001:db8:0:1::5'), addressKey('2001:db8:0:2::5'));
  assert.equal(addressKey('::1'), '0:0:0:0::/64');
  const req = { socket: { remoteAddress: '10.0.0.1' }, headers: { 'x-forwarded-for': '1.1.1.1, 192.0.2.7' } };
  assert.equal(clientAddress(req, false), '10.0.0.1');
  assert.equal(clientAddress(req, true), '192.0.2.7');
  assert.equal(clientAddress({ ...req, headers: { 'x-forwarded-for': 'x\ny' } }, true), '10.0.0.1');
});

test('no TLS beyond the loopback unless the owner says so', () => {
  assert.equal(tlsFromEnvironment({}, ['127.0.0.1', '::1']), null);
  assert.throws(() => tlsFromEnvironment({}, ['0.0.0.0', '127.0.0.1']), /Refusing to bind/);
  assert.throws(() => tlsFromEnvironment({}, ['127.0.0.1', '192.0.2.1']), /Refusing to bind/);
  assert.throws(() => tlsFromEnvironment({ ALLOW_INSECURE_BIND: 'no' }, ['0.0.0.0']), /Refusing to bind/);
  assert.equal(tlsFromEnvironment({ ALLOW_INSECURE_BIND: '1' }, ['0.0.0.0']), null);
  assert.throws(() => tlsFromEnvironment({ TLS_CERT: 'x' }, ['127.0.0.1']), /both, or neither/);
});

function selfSigned(dir) {
  const [key, cert] = [path.join(dir, 'key.pem'), path.join(dir, 'cert.pem')];
  try {
    const args = ['req', '-x509', '-newkey', 'rsa:2048', '-nodes', '-days', '1', '-subj', '//CN=localhost', '-keyout', key, '-out', cert];
    if (process.platform !== 'win32') args[args.indexOf('//CN=localhost')] = '/CN=localhost';
    execFileSync('openssl', args, { stdio: 'ignore' });
  } catch {
    return null;
  }
  return { key: fs.readFileSync(key), cert: fs.readFileSync(cert) };
}

test('TLS: nothing older than 1.2, no plain ws:// on the same port', async (t) => {
  const tlsOptions = selfSigned(tempDir(t));
  if (!tlsOptions) {
    t.skip('no openssl to make a certificate with');
    return;
  }
  const { srv } = await startServer({ tlsOptions });
  // without this it is the client that doesn't offer the old version
  const oldCiphers = (version) => (version === 'TLSv1.1' ? { ciphers: 'ALL:@SECLEVEL=0' } : {});
  const handshake = (maxVersion) =>
    new Promise((resolve) => {
      const socket = tls.connect(
        { port: srv.port(), host: '127.0.0.1', rejectUnauthorized: false, minVersion: 'TLSv1', maxVersion, ...oldCiphers(maxVersion) },
        () => {
          resolve(socket.getProtocol());
          socket.destroy();
        }
      );
      socket.on('error', () => resolve('refused'));
    });
  assert.equal(await handshake('TLSv1.1'), 'refused');
  assert.equal(await handshake('TLSv1.2'), 'TLSv1.2');
  assert.equal(await handshake('TLSv1.3'), 'TLSv1.3');
  await assert.rejects(openClient(`ws://127.0.0.1:${srv.port()}`));
  const ws = await openClient(`wss://127.0.0.1:${srv.port()}`, { rejectUnauthorized: false });
  await stopServer(srv, ws);
});

// --- connections of anyone ---

function rawSocket(port, text = '', options = {}) {
  const socket = net.connect({ port, host: '127.0.0.1', ...options });
  socket.received = '';
  socket.on('data', (data) => {
    socket.received += data;
  });
  socket.on('error', () => {});
  socket.ended = new Promise((resolve) => {
    socket.once('close', resolve);
  });
  if (text) socket.write(text);
  return socket;
}

const UPGRADE = 'GET / HTTP/1.1\r\nHost: x\r\nConnection: Upgrade\r\nUpgrade: websocket\r\nSec-WebSocket-Version: 13\r\n';
const KEY = 'Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n';

test('connections that say nothing, or say it slowly, are ended', async () => {
  const httpTimeouts = { tlsHandshakeMs: 200, headersMs: 200, requestMs: 300, keepAliveMs: 100, checkEveryMs: 50 };
  const { srv } = await startServer({ httpTimeouts, authTimeoutMs: 200 });
  const slow = [rawSocket(srv.port()), rawSocket(srv.port(), 'GET / HTTP/1.1\r\nHost: x\r\nX-A: b')];
  const body = rawSocket(srv.port(), 'POST / HTTP/1.1\r\nHost: x\r\nContent-Length: 100\r\n\r\nabc');
  // logged in to the socket, but not to the server
  const silent = await openClient(`ws://127.0.0.1:${srv.port()}`);
  const trickle = setInterval(() => slow[1].write('c'), 40);
  await Promise.race([Promise.all([...slow, body].map((s) => s.ended)), delay(3000, 'open', { ref: false })]).then((result) =>
    assert.notEqual(result, 'open')
  );
  clearInterval(trickle);
  assert.equal(await silent.closed, 4008, 'the game tries again');
  assert.deepEqual(silent.inbox, []);
  await stopServer(srv);
});

test('one address holds only so many connections, another still gets in', async () => {
  const { srv } = await startServer();
  const held = Array.from({ length: SOCKETS.game.perAddress }, () => rawSocket(srv.port()));
  await Promise.all(held.map((socket) => once(socket, 'connect')));
  await delay(50);
  await rawSocket(srv.port()).ended;
  const other = rawSocket(srv.port(), 'GET / HTTP/1.1\r\nHost: x\r\n\r\n', { localAddress: '127.0.0.2' });
  await other.ended;
  assert.match(other.received, /^HTTP\/1\.1 426 /);
  held.forEach((socket) => socket.destroy());
  await stopServer(srv);
});

test('malformed upgrades, headers and frames end only their own connection', async () => {
  const { srv, url } = await startServer();
  const refused = async (text, status) => {
    const socket = rawSocket(srv.port(), text);
    await socket.ended;
    assert.match(socket.received, new RegExp(`^HTTP/1\\.1 ${status} `), text.slice(0, 80));
  };
  await refused('nonsense\r\n\r\n', 400);
  await refused(`${UPGRADE}\r\n`, 400);
  await refused(`${UPGRADE}Sec-WebSocket-Key: short\r\n\r\n`, 400);
  await refused(`${UPGRADE}${KEY}X-Big: ${'a'.repeat(20000)}\r\n\r\n`, 431);
  await refused(`${UPGRADE}${KEY}Origin: https://example.com\r\n\r\n`, 403);

  const alice = await login(url, 'Alice');
  for (const frame of ['ffffffffffffffff', '81ff7fffffffffffffff00000000', '0180000000', '8180ff']) {
    const socket = rawSocket(srv.port(), `${UPGRADE}${KEY}\r\n`);
    await once(socket, 'data');
    socket.write(Buffer.from(frame, 'hex'));
    await delay(20);
    socket.destroy();
  }
  const big = await openClient(url);
  big.on('error', () => {});
  big.send('x'.repeat(MAX_MESSAGE_BYTES + 1));
  await big.closed;

  send(alice, { type: 'ping', t: 5 });
  assert.equal((await alice.next('pong')).t, 5);
  await stopServer(srv, alice);
});

test('a web page can not open a connection', async () => {
  const { srv, url } = await startServer();
  await assert.rejects(openClient(url, { origin: 'https://example.com' }), /403/);
  await assert.rejects(openClient(url, { origin: 'null' }), /403/);
  await stopServer(srv);
});

test('nothing but a login before the login, and only a small one', async () => {
  const { srv, rooms, url } = await startServer();
  for (const message of [{ type: 'chat', text: 'x' }, { type: 'ping', t: 1 }, consist('a'), { type: 'nonsense' }]) {
    const ws = await openClient(url);
    send(ws, message);
    assert.equal(await ws.closed, 4001);
  }
  const ws = await openClient(url);
  send(ws, { type: 'auth', login: 'Alice', password: PASSWORD, scenery: 'test.scn', pad: 'x'.repeat(5000) });
  assert.equal(await ws.closed, 4001);
  assert.equal(rooms.players.size, 0);
  await stopServer(srv);
});

test('an error in one connection leaves the others alone', async () => {
  const { srv, rooms, url } = await startServer();
  const [alice, bob] = [await login(url, 'Alice'), await login(url, 'Bob')];
  const { appendChat, leave } = rooms;
  const fail = () => {
    throw new Error('test\nerror');
  };
  rooms.appendChat = fail;
  rooms.leave = fail;
  send(alice, { type: 'chat', text: 'x' });
  await delay(30);
  alice.terminate();
  await delay(30);
  Object.assign(rooms, { appendChat, leave });
  send(bob, { type: 'ping', t: 1 });
  assert.equal((await bob.next('pong')).t, 1);
  await stopServer(srv, bob);
});

test('a receiver that does not read loses the states first, then its connection', () => {
  const calls = [];
  const ws = (bufferedAmount) => ({
    readyState: 1,
    bufferedAmount,
    send: () => calls.push('send'),
    terminate: () => calls.push('terminate'),
  });
  sendBounded(ws(0), 'x', true);
  sendBounded(ws(HIGH_WATERMARK_BYTES + 1), 'x', true);
  sendBounded(ws(HIGH_WATERMARK_BYTES + 1), 'x');
  sendBounded(ws(CRITICAL_WATERMARK_BYTES + 1), 'x');
  assert.deepEqual(calls, ['send', 'send', 'terminate']);
});

// --- logged-in players ---

test('a driver has no say of the dispatcher, and nobody speaks for another', async () => {
  const { srv, rooms, url } = await startServer();
  const [alice, bob, disp] = [await login(url, 'Alice'), await login(url, 'Bob'), await login(url, 'Disp', { scenery: 'other.scn' })];
  send(alice, { type: 'dispatcher_event', event: 'ev', role: 'dispatcher' });
  send(alice, { type: 'dispatcher_light', model: 'sig', index: 0, level: 1 });
  send(alice, { type: 'role_status', role: 'dispatcher' });
  // a dispatcher of another room, naming this one
  send(disp, { type: 'dispatcher_event', event: 'ev', scenery: 'test.scn', sceneryKey: 'test.scn' });
  send(alice, { type: 'chat', text: 'x', playerId: bob.ok.playerId, login: 'Disp', role: 'dispatcher' });

  const chat = await bob.next('chat');
  assert.deepEqual([chat.playerId, chat.login, chat.role], [alice.ok.playerId, 'Alice', 'driver']);
  assert.equal(bob.inbox.some((m) => m.type === 'dispatcher_event' || m.type === 'dispatcher_light'), false);
  assert.deepEqual(rooms.getDispatcherReplay('test.scn'), []);
  await stopServer(srv, alice, bob, disp);
});

test('only the states of vehicles the player holds go out, and an unchanged consist only once', async () => {
  const { srv, url } = await startServer();
  const [alice, bob] = [await login(url, 'Alice'), await login(url, 'Bob')];
  send(alice, state(vehicle('EU07-1', 0)));
  send(alice, consist('EU07-1'));
  send(alice, consist('EU07-1'));
  send(alice, state(vehicle('EU07-1', 0), vehicle('AI-train', 16)));
  await bob.next('player_consist');
  assert.deepEqual((await bob.next('player_state')).vehicles.map((v) => v.name), ['EU07-1']);

  send(bob, consist('EU07-1'));
  await bob.next('consist_rejected');
  send(bob, state(vehicle('EU07-1', 9000)));
  await delay(50);
  assert.equal(bob.inbox.some((m) => m.type === 'player_consist'), false);
  assert.equal(alice.inbox.some((m) => m.type === 'player_state'), false);
  await stopServer(srv, alice, bob);
});

test('the vehicles of a room, and the new ones an account shows, are limited', async () => {
  const rooms = new RoomManager();
  const full = Array.from({ length: MAX_VEHICLES_PER_ROOM - 1 }, () => ({}));
  rooms.join({ id: 'a', login: 'a', scenery: 't.scn', consist: full, state: [] });
  rooms.join({ id: 'b', login: 'b', scenery: 't.scn', consist: [], state: [] });
  const claim = rooms.claimConsistVehicles('t.scn', 'b', [{ name: '1' }, { name: '2' }]);
  assert.deepEqual([claim.accepted.length, claim.roomFull], [1, true]);

  const { srv, url } = await startServer();
  const alice = await login(url, 'Alice');
  const train = (skin) => ({
    type: 'consist',
    vehicles: Array.from({ length: 64 }, (_, i) => ({ name: `v${i}`, basedir: 'pkp', typename: 'wagon', skin })),
  });
  for (const skin of ['a', 'b', 'c', 'd', 'a', 'e']) {
    send(alice, train(skin));
    await delay(520); // the budget of the second
  }
  assert.deepEqual(await alice.next('rejected'), { type: 'rejected', what: 'consist', reason: 'vehicles' });
  assert.equal(alice.inbox.some((m) => m.type === 'rejected'), false, 'a shown before costs nothing');
  await stopServer(srv, alice);
});

test('radio only from where the train is', async () => {
  const { srv, url } = await startServer();
  const [alice, bob] = [await login(url, 'Alice'), await login(url, 'Bob')];
  const stop = (x) => ({ type: 'radio_stop', channel: 1, pos: [x, 0, 0] });
  send(alice, stop(0));
  assert.deepEqual(await alice.next('rejected'), { type: 'rejected', what: 'radio_stop', reason: 'position' });
  send(alice, consist('EU07-1'));
  send(alice, state(vehicle('EU07-1', 0)));
  send(alice, stop(5000));
  send(alice, stop(50));
  assert.deepEqual((await bob.next('radio_stop')).pos, [50, 0, 0]);
  assert.equal(bob.inbox.some((m) => m.type === 'radio_stop'), false);
  await stopServer(srv, alice, bob);
});

test('the map of the tracks: one player of a room sends it at a time', () => {
  const rooms = new RoomManager();
  for (const id of ['a', 'b']) rooms.join({ id, login: id, scenery: 't.scn', consist: [], state: [] });
  const part = (chunk, x) => ({ chunk, total: 2, segments: [[x, 0, 0, 0]] });
  rooms.addTrackMapChunk('t.scn', 'a', part(0, 1), 0);
  rooms.addTrackMapChunk('t.scn', 'b', part(0, 2), 0);
  rooms.addTrackMapChunk('t.scn', 'b', part(1, 2), 0);
  assert.equal(rooms.hasTrackMap('t.scn'), false);
  rooms.addTrackMapChunk('t.scn', 'b', part(0, 2), 60000); // a never finished
  rooms.addTrackMapChunk('t.scn', 'b', part(1, 2), 60000);
  assert.deepEqual(rooms.getTrackMap('t.scn'), [[2, 0, 0, 0], [2, 0, 0, 0]]);
});

// --- movement ---

function drive() {
  const guard = new MovementGuard();
  guard.setConsist([{ name: 'loco', length: 16 }, { name: 'wagon', length: 20 }]);
  const at = (x, vel, now) => guard.check([vehicle('loco', x, vel), vehicle('wagon', x - 18, vel)], now);
  return { guard, at };
}

test('movement: a train at its speed passes, also with a jittery and a stalled network', () => {
  const { at } = drive();
  let now = 1000;
  let x = 90000; // the first place may be anywhere
  for (let i = 0; i < 2000; i++) {
    x += (160 / 3.6) * 0.05;
    now += i % 10 === 0 ? 500 : 0; // ten states at once
    assert.equal(at(x, 160, now), 'ok', `state ${i}`);
  }
  now += 12000;
  for (let i = 0; i < 240; i++) {
    x += (160 / 3.6) * 0.05;
    assert.equal(at(x, 160, now), 'ok', 'what a stall of 12 s held back');
  }
});

test('movement: faster than reported or jumping is refused, one jump is taken in the end, more are not', () => {
  const { at } = drive();
  let now = 1000;
  let x = 0;
  const fast = [];
  for (let i = 0; i < 200; i++) {
    x += 5; // 360 km/h
    now += 50;
    fast.push(at(x, 40, now));
  }
  assert.ok(fast.includes('refused'));

  const jump = drive();
  assert.equal(jump.at(0, 0, 0), 'ok');
  assert.equal(jump.at(5000, 0, 50), 'refused');
  assert.equal(jump.at(5000, 0, 1000), 'refused');
  assert.equal(jump.at(5000, 0, 2100), 'ok', 'a player moved by the game goes on from the new place');
  assert.equal(jump.at(0, 0, 2150), 'refused');
  assert.equal(jump.at(5000, 0, 2200), 'ok');
  assert.equal(jump.at(0, 0, 2250), 'refused');
  assert.equal(jump.at(5000, 0, 2300), 'ok');
  assert.equal(jump.at(0, 0, 2350), 'banned');
});

test('movement: one player has one train, and leaving a vehicle out does not move it', () => {
  const { guard, at } = drive();
  assert.equal(guard.check([vehicle('loco', 0), vehicle('wagon', 3000)], 0), 'refused');
  const other = drive();
  assert.equal(other.at(0, 0, 0), 'ok');
  assert.equal(other.guard.check([vehicle('wagon', -18)], 50), 'ok');
  assert.equal(other.at(5000, 0, 100), 'refused');
  // another train may be anywhere
  other.guard.setConsist([{ name: 'other', length: 16 }]);
  assert.equal(other.guard.check([vehicle('other', 70000)], 150), 'ok');
  assert.equal(at(0, 0, 3000), 'ok');
});

test('movement: a player whose train keeps jumping is warned, disconnected and kept out for a while', async () => {
  const { srv, rooms, url } = await startServer();
  const alice = await login(url, 'Alice');
  send(alice, consist('EU07-1'));
  for (let i = 0; i < 10; i++) send(alice, state(vehicle('EU07-1', i % 2 ? 5000 : 0)));
  assert.deepEqual(await alice.next('rejected'), { type: 'rejected', what: 'state', reason: 'movement' });
  await alice.next('kicked');
  assert.equal(await alice.closed, 4003);
  assert.equal(rooms.players.size, 0);

  const again = await openClient(url);
  send(again, { type: 'auth', login: 'Alice', password: PASSWORD, scenery: 'test.scn' });
  assert.match((await again.next('auth_error')).reason, /zablokowane/);
  await stopServer(srv, again);
});
