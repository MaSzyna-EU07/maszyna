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
import fs from 'node:fs';
import http from 'node:http';
import net from 'node:net';
import os from 'node:os';
import path from 'node:path';
import { AccountStore } from '../src/accounts.js';
import { AdminStore } from '../src/admins.js';
import { createAdminServer } from '../src/adminServer.js';
import { MAX_PANEL_BODY_BYTES, PANEL_LOGIN_LIMITS } from '../src/limits.js';
import { RoomManager } from '../src/rooms.js';

const ADMIN = { login: 'admin', password: 'a long enough one' };

// The panel with stores in a temporary folder. `call` sends a request as given, without what fetch() adds or leaves out.
async function startPanel(t, options = {}) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'eu07-panel-'));
  const [accounts, admins, rooms] = [new AccountStore(dir), new AdminStore(dir), new RoomManager()];
  await admins.create(ADMIN);
  const server = createAdminServer({ port: 0, wsPort: 1, accounts, admins, rooms, startedAt: Date.now(), ...options });
  if (!server.listening) await once(server, 'listening');
  const { port } = server.address();
  t.after(() => {
    server.closeAllConnections();
    server.close();
    fs.rmSync(dir, { recursive: true, force: true });
  });

  const call = (method, url, { body, headers = {} } = {}) =>
    new Promise((resolve, reject) => {
      const req = http.request({ host: '127.0.0.1', port, method, path: url, headers, agent: false }, (res) => {
        let text = '';
        res.on('data', (chunk) => {
          text += chunk;
        });
        res.on('end', () => resolve({ status: res.statusCode, headers: res.headers, text }));
      });
      req.on('error', reject);
      if (body !== undefined) {
        req.setHeader('Content-Type', headers['Content-Type'] ?? 'application/json');
        req.write(typeof body === 'string' ? body : JSON.stringify(body));
      }
      req.end();
    });
  const logIn = async (fields = {}, headers = {}) => {
    const res = await call('POST', '/api/admin/login', { body: { ...ADMIN, ...fields }, headers });
    return { ...res, cookie: res.headers['set-cookie']?.[0].split(';')[0] };
  };
  return { call, logIn, accounts, admins, rooms, port };
}

const ROUTES = [
  ['GET', '/api/admin/me'], ['PATCH', '/api/admin/password'], ['GET', '/api/admins'], ['POST', '/api/admins'],
  ['DELETE', '/api/admins/x'], ['GET', '/api/status'], ['GET', '/api/accounts'], ['POST', '/api/accounts'],
  ['PATCH', '/api/accounts/x'], ['DELETE', '/api/accounts/x'], ['POST', '/api/players/x/stop'], ['POST', '/api/players/x/kick'],
  ['GET', '/api/rooms/x/map'], ['GET', '/api/nothing'],
];

test('panel: every request but the login needs a session', async (t) => {
  const { call, logIn } = await startPanel(t);
  for (const [method, url] of ROUTES) {
    assert.equal((await call(method, url)).status, 401, `${method} ${url}`);
    assert.equal((await call(method, url, { headers: { Cookie: 'eu07_admin_session=%zz; __proto__=1' } })).status, 401);
  }
  const { cookie } = await logIn();
  assert.equal((await call('GET', '/api/admin/me', { headers: { Cookie: cookie } })).status, 200);
  assert.equal((await call('GET', `/api/admin/me?${cookie}`)).status, 401, 'not in the address');
  assert.equal((await call('POST', '/api/admin/logout', { headers: { Cookie: cookie } })).status, 200);
  assert.equal((await call('GET', '/api/admin/me', { headers: { Cookie: cookie } })).status, 401);
});

test('panel: the cookie of the session, with TLS and without', async (t) => {
  const plain = await (await startPanel(t)).logIn();
  assert.match(plain.headers['set-cookie'][0], /^eu07_admin_session=[0-9a-f]{64}; HttpOnly; SameSite=Strict; Path=\/; Max-Age=\d+$/);
  const secure = await (await startPanel(t, { trustProxy: true })).logIn();
  assert.match(secure.headers['set-cookie'][0], /^__Host-eu07_admin_session=[0-9a-f]{64}; .*; Secure$/);
  assert.match(secure.headers['strict-transport-security'], /max-age/);
});

test('panel: the answers carry the headers against framing, scripts and guessed types', async (t) => {
  const { call } = await startPanel(t);
  for (const url of ['/', '/app.js', '/style.css', '/api/status', '/nothing']) {
    const { headers } = await call('GET', url);
    const policy = headers['content-security-policy'];
    assert.match(policy, /default-src 'none'.*script-src 'self'.*frame-ancestors 'none'/);
    assert.doesNotMatch(policy, /unsafe|\*|https?:|data:/);
    assert.equal(headers['x-frame-options'], 'DENY');
    assert.equal(headers['x-content-type-options'], 'nosniff');
    assert.equal(headers['cache-control'], 'no-store');
  }
});

test('panel: its page works under that policy and never writes HTML from data', async (t) => {
  const { call } = await startPanel(t);
  const html = (await call('GET', '/')).text;
  assert.doesNotMatch(html, /<style|\sstyle=|\son\w+=|<script(?! src="\/app\.js">)|javascript:/i);
  const js = (await call('GET', '/app.js')).text;
  assert.doesNotMatch(js, /innerHTML|outerHTML|insertAdjacentHTML|document\.write|\beval\(|new Function|DOMParser/);
});

test('panel: only its three files are served', async (t) => {
  const { call } = await startPanel(t);
  for (const url of ['/../data/admins.json', '/..%2fdata/admins.json', '/%2e%2e/src/index.js', '/..\\data\\admins.json', '//app.js', '/index.html']) {
    const res = await call('GET', url);
    assert.equal(res.status, 401, url);
    assert.doesNotMatch(res.text, /passwordHash|import /);
  }
});

test('panel: requests that other sites make are refused, also with the cookie', async (t) => {
  const { call, logIn, accounts, port } = await startPanel(t);
  const { cookie } = await logIn();
  const account = { email: 'a@example.com', login: 'Jan', password: 'dobre-haslo' };
  const create = (headers) => call('POST', '/api/accounts', { body: account, headers: { Cookie: cookie, ...headers } });
  assert.equal((await create({ Origin: 'https://example.com' })).status, 403);
  assert.equal((await create({ Origin: 'null' })).status, 403);
  assert.equal((await create({ Origin: `http://127.0.0.1:${port + 1}` })).status, 403);
  assert.equal((await create({ 'Sec-Fetch-Site': 'same-site' })).status, 403);
  assert.equal((await create({ 'Content-Type': 'text/plain' })).status, 415);
  assert.equal((await logIn({}, { Origin: 'https://example.com' })).status, 403);
  assert.equal(accounts.list().length, 0);
  assert.equal((await create({ Origin: `http://127.0.0.1:${port}` })).status, 201);
});

test('panel: guessing the password', async (t) => {
  const { logIn } = await startPanel(t);
  for (let i = 0; i < PANEL_LOGIN_LIMITS.failsPerAccountAndAddress.limit; i++) {
    const { status, text } = await logIn(i % 2 ? { password: 'wrong' } : { login: 'nobody', password: 'wrong' });
    assert.equal(status, 401);
    assert.match(text, /Nieprawidłowy login lub hasło/, 'the same for a login that exists');
  }
  let last;
  for (let i = 0; i < PANEL_LOGIN_LIMITS.attemptsPerAddress.limit; i++) last = await logIn({ password: 'wrong' });
  assert.equal(last.status, 429);
  assert.equal((await logIn()).status, 429, 'also with the right one');
});

test('panel: bodies that are too big or malformed', async (t) => {
  const { call, logIn } = await startPanel(t);
  const post = (body) => call('POST', '/api/admin/login', { body });
  assert.equal((await post(`"${'x'.repeat(MAX_PANEL_BODY_BYTES)}"`)).status, 413);
  for (const body of ['{', 'null', '[]', '"x"']) assert.equal((await post(body)).status, 400);
  assert.equal((await post({ login: { a: 1 }, password: ['x'] })).status, 401);
  const { cookie } = await logIn();
  assert.equal((await call('DELETE', '/api/accounts/%zz', { headers: { Cookie: cookie } })).status, 404);
  assert.equal((await call('DELETE', '/api/accounts/__proto__', { headers: { Cookie: cookie } })).status, 404);
});

test('panel: an error inside does not show its text', async (t) => {
  const { call, logIn, accounts } = await startPanel(t);
  const { cookie } = await logIn();
  accounts.list = () => {
    throw new Error('EACCES: C:\\secret');
  };
  const res = await call('GET', '/api/accounts', { headers: { Cookie: cookie } });
  assert.equal(res.status, 500);
  assert.doesNotMatch(res.text, /secret/);
});

test('panel: a changed password or a deleted administrator ends the other sessions', async (t) => {
  const { call, logIn, admins } = await startPanel(t);
  const [first, second] = [await logIn(), await logIn()];
  const me = async ({ cookie }) => (await call('GET', '/api/admin/me', { headers: { Cookie: cookie } })).status;
  const change = (currentPassword, newPassword) =>
    call('PATCH', '/api/admin/password', { body: { currentPassword, newPassword }, headers: { Cookie: first.cookie } });
  assert.equal((await change('wrong', 'another long one')).status, 400);
  assert.equal((await change(ADMIN.password, 'short')).status, 400);
  assert.equal((await change(ADMIN.password, 'another long one')).status, 200);
  assert.deepEqual([await me(first), await me(second)], [200, 401]);

  const other = await admins.create({ login: 'other', password: 'a third long one' });
  const third = await logIn({ login: 'other', password: 'a third long one' });
  assert.equal(await me(third), 200);
  assert.equal((await call('DELETE', `/api/admins/${other.id}`, { headers: { Cookie: first.cookie } })).status, 200);
  assert.equal(await me(third), 401);
});

test('panel: a request sent slowly is ended', async (t) => {
  const httpTimeouts = { tlsHandshakeMs: 200, headersMs: 200, requestMs: 300, keepAliveMs: 100, checkEveryMs: 50 };
  const { call, port } = await startPanel(t, { httpTimeouts });
  const socket = net.connect(port, '127.0.0.1');
  socket.on('error', () => {});
  socket.resume();
  socket.write('POST /api/admin/login HTTP/1.1\r\nHost: x\r\nContent-Type: application/json\r\nContent-Length: 50\r\n\r\n{');
  await once(socket, 'close');
  assert.equal((await call('GET', '/')).status, 200);
});
