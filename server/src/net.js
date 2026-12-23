/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

import fs from 'node:fs';
import http from 'node:http';
import https from 'node:https';
import net from 'node:net';
import { HTTP_TIMEOUTS, MAX_HEADER_BYTES } from './limits.js';

function isLoopbackHost(host) {
  return host === '127.0.0.1' || host === '::1' || host === 'localhost';
}

// The TLS options from the environment, null for a server without TLS. Throws where that would send passwords in the clear
// over a network and the owner didn't say so.
export function tlsFromEnvironment(env, hosts) {
  if (Boolean(env.TLS_CERT) !== Boolean(env.TLS_KEY)) {
    throw new Error('[srv] Refusing to start: TLS_CERT and TLS_KEY have to be set both, or neither.');
  }
  if (env.TLS_CERT) {
    return { cert: fs.readFileSync(env.TLS_CERT), key: fs.readFileSync(env.TLS_KEY) };
  }
  if (hosts.every(isLoopbackHost)) {
    console.warn('[srv] TLS_CERT / TLS_KEY not set — listening on loopback only.');
    return null;
  }
  if (env.ALLOW_INSECURE_BIND === '1') {
    console.warn('[srv] TLS_CERT / TLS_KEY not set — ALLOW_INSECURE_BIND=1, listening without TLS beyond loopback.');
    return null;
  }
  throw new Error(
    '[srv] Refusing to bind outside 127.0.0.1/::1 without TLS_CERT & TLS_KEY (set ALLOW_INSECURE_BIND=1 only behind a trusted TLS proxy).'
  );
}

// What the limits per address count by: the IPv4 address, or the first 64 bits of an IPv6 one, as a single customer
// gets at least that many addresses.
export function addressKey(ip) {
  const address = String(ip ?? 'unknown').replace(/^::ffff:(?=\d+\.)/i, '');
  if (!net.isIPv6(address)) return address;
  const plain = address.split('%')[0];
  const [head, tail = ''] = plain.split('::');
  const first = head ? head.split(':') : [];
  const last = tail ? tail.split(':') : [];
  const missing = plain.includes('::') ? Math.max(0, 8 - first.length - last.length) : 0;
  const groups = [...first, ...new Array(missing).fill('0'), ...last].slice(0, 4);
  return `${groups.map((group) => Number.parseInt(group, 16).toString(16)).join(':')}::/64`;
}

// The address of the client. X-Forwarded-For counts only behind a proxy the owner trusts, and then only its last entry, the
// one the proxy itself added.
export function clientAddress(req, trustProxy) {
  const direct = req.socket?.remoteAddress ?? 'unknown';
  if (!trustProxy) return direct;
  const forwarded = String(req.headers['x-forwarded-for'] ?? '').split(',').at(-1).trim();
  return net.isIP(forwarded) ? forwarded : direct;
}

function limitSockets(server, { total, perAddress }) {
  const open = new Map();
  server.maxConnections = total;
  server.on('connection', (socket) => {
    const key = addressKey(socket.remoteAddress);
    const count = (open.get(key) ?? 0) + 1;
    if (count > perAddress) {
      socket.destroy();
      return;
    }
    open.set(key, count);
    socket.once('close', () => {
      const left = open.get(key) - 1;
      if (left > 0) open.set(key, left);
      else open.delete(key);
    });
  });
}

// An HTTP(S) server that doesn't wait long for slow clients and doesn't take any number of them.
export function createGuardedServer({ tlsOptions, handler, sockets, timeouts = HTTP_TIMEOUTS }) {
  const options = {
    headersTimeout: timeouts.headersMs,
    requestTimeout: timeouts.requestMs,
    keepAliveTimeout: timeouts.keepAliveMs,
    connectionsCheckingInterval: timeouts.checkEveryMs,
    maxHeaderSize: MAX_HEADER_BYTES,
  };
  const server = tlsOptions
    ? https.createServer(
        { ...options, ...tlsOptions, minVersion: 'TLSv1.2', handshakeTimeout: timeouts.tlsHandshakeMs },
        handler
      )
    : http.createServer(options, handler);
  limitSockets(server, sockets);
  return server;
}
