/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The load of a full room, on the loopback of this machine. Not a part of `npm test`.
//   node test/load.js [--players 64] [--vehicles 10] [--seconds 30] [--km 60]
// The players drive at 100 km/h, their trains spread evenly over so many km of a line (0: all in one place). The server runs
// in a process of its own, so that its processor time and memory are only its own.

import { fork } from 'node:child_process';
import { on, once } from 'node:events';
import { monitorEventLoopDelay } from 'node:perf_hooks';
import { setTimeout as delay } from 'node:timers/promises';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { WebSocket } from 'ws';
import { RoomManager } from '../src/rooms.js';
import { createWsServer } from '../src/wsServer.js';

const SPEED_KMH = 100;
const STATE_MS = 50;
const CLIENT_PROCESSES = 8;
const now = () => performance.timeOrigin + performance.now(); // the same in all the processes, unlike performance.now()

async function runServer() {
  console.log = () => {};
  const byLogin = (login) => ({ id: login, login, email: '', role: 'driver', muted: false });
  const accounts = { findById: byLogin, verify: async (login) => byLogin(login) };
  const server = createWsServer({ port: 0, accounts, rooms: new RoomManager() });
  while (!server.port()) await delay(5);

  const loop = monitorEventLoopDelay({ resolution: 10 });
  loop.enable();
  let cpu = process.cpuUsage();
  let from = now();
  process.on('message', (request) => {
    if (request === 'reset') {
      loop.reset();
      cpu = process.cpuUsage();
      from = now();
      return;
    }
    const used = process.cpuUsage(cpu);
    process.send({
      cpuPercent: (used.user + used.system) / 10 / (now() - from),
      loopP99Ms: loop.percentile(99) / 1e6,
      ...process.memoryUsage(),
    });
  });
  process.send({ port: server.port() });
}

function stateOf(train, metres, vehicles) {
  return JSON.stringify({
    type: 'state',
    t: now(),
    vehicles: Array.from({ length: vehicles }, (_, i) => {
      const x = metres - i * 20;
      const track = `tor_szlakowy_${Math.trunc(x / 500)}`;
      return {
        name: `${train}-${i}`, track, pos: [x + 0.1234567, 201.38712345, 13.7123456789],
        front: [0.99987654321, 0.0012345678, 0.0123456789], up: [-0.0012345678, 0.99999876543, 0], left: [-0.0123456789, 0, 0.99992345678],
        vel: SPEED_KMH + 0.123456789, pant_front: false, pant_rear: i === 0, lights_front: i ? 0 : 1025, lights_rear: 0,
        high_beam: false, dim_headlights: true, headlights_a_off: false, headlights_b_off: false, cab_active: i ? 0 : 1,
        interior_light: 0, compartment_lights: true, door_left: 0, door_right: 0, door_left_opening: false, door_left_closing: false,
        door_right_opening: false, door_right_closing: false, door_locked: true, horn: 0, converter: true, compressor: false,
        pant_comp: false, br_vent: false,
        axles: [
          { track, path: 0, dist: 123.456789012, dir: 1 },
          { track, path: 0, dist: 113.456789012, dir: 1 },
        ],
      };
    }),
  });
}

function connect(url, received) {
  const ws = new WebSocket(url);
  let latencies = null;
  ws.on('message', (data) => {
    received.messages++;
    received.bytes += data.length;
    // `t` is near the beginning; one in 16 is enough
    if (latencies === null || received.messages % 16 !== 0) return;
    const sentAt = /"player_state".*?"t":([\d.]+)/.exec(data.toString('latin1', 0, 200));
    if (sentAt) latencies.push(now() - Number(sentAt[1]));
  });
  ws.on('close', (code) => {
    received.closed.push(code);
  });
  ws.measure = (into) => {
    latencies = into;
  };
  return ws;
}

async function runClients() {
  const orders = on(process, 'message'); // kept in order, also when this process is too busy to take each in time
  const next = async () => (await orders.next()).value[0];
  const { url, first, count, options } = await next();
  const received = { messages: 0, bytes: 0, closed: [], latencies: [] };
  const trains = [];
  for (let i = first; i < first + count; i++) {
    const ws = connect(url, received);
    await once(ws, 'open');
    ws.send(JSON.stringify({ type: 'auth', login: `player${i}`, password: 'x', scenery: 'load.scn' }));
    await once(ws, 'message');
    const vehicles = Array.from({ length: options.vehicles }, (_, k) => ({
      name: `player${i}-${k}`, basedir: 'pkp/eu07_v1', typename: 'eu07-001', skin: '', reversed: false, length: 20,
    }));
    ws.send(JSON.stringify({ type: 'consist', vehicles }));
    trains.push({ ws, name: `player${i}`, start: (i * options.km * 1000) / options.players });
  }
  process.send('ready');
  await next();

  const startedAt = now();
  const senders = trains.map(({ ws, name, start }, i) => {
    const send = () => ws.send(stateOf(name, start + ((now() - startedAt) / 3600) * SPEED_KMH, options.vehicles));
    return setTimeout(() => {
      senders.push(setInterval(send, STATE_MS));
    }, (i * STATE_MS) / trains.length);
  });
  await next(); // the first seconds aren't counted
  Object.assign(received, { messages: 0, bytes: 0 });
  for (const { ws } of trains) ws.measure(received.latencies);
  await next();
  senders.forEach(clearInterval);
  process.send(received, () => process.exit());
}

const percentile = (sorted, share) => sorted[Math.min(sorted.length - 1, Math.floor(sorted.length * share))] ?? Number.NaN;

async function main() {
  const { values } = parseArgs({
    options: Object.fromEntries(['players', 'vehicles', 'seconds', 'km'].map((name) => [name, { type: 'string' }])),
  });
  const options = { players: 64, vehicles: 10, seconds: 30, km: 60 };
  for (const [name, value] of Object.entries(values)) options[name] = Number(value);

  let ended = false;
  const start = (role) =>
    fork(fileURLToPath(import.meta.url), [], { env: { ...process.env, LOAD_ROLE: role } }).once('exit', (code) => {
      if (ended) return;
      console.error(`The process of the ${role} ended before the test did (${code}).`);
      process.exit(1);
    });
  const ask = async (child, request) => {
    child.send(request);
    return (await once(child, 'message'))[0];
  };
  const server = start('server');
  const [{ port }] = await once(server, 'message');
  const clients = [];
  const each = Math.ceil(options.players / CLIENT_PROCESSES);
  for (let first = 0; first < options.players; first += each) {
    const child = start('clients');
    child.send({ url: `ws://127.0.0.1:${port}`, first, count: Math.min(each, options.players - first), options });
    await once(child, 'message');
    clients.push(child);
  }
  for (const child of clients) child.send('drive');
  await delay(5000);
  const before = await ask(server, 'measure');
  server.send('reset');
  for (const child of clients) child.send('count');
  await delay(options.seconds * 1000);
  const after = await ask(server, 'measure');
  ended = true;
  const results = await Promise.all(clients.map((child) => ask(child, 'stop')));
  server.kill();

  const latencies = results.flatMap((result) => result.latencies).sort((a, b) => a - b);
  const total = (field) => results.reduce((sum, result) => sum + result[field], 0);
  const mib = (bytes) => (bytes / 1024 / 1024).toFixed(0);
  console.log(`${options.players} players, trains of ${options.vehicles} vehicles over ${options.km} km, ${options.seconds} s`);
  console.log(`state sent by a player: ${(stateOf('player1', 1000, options.vehicles).length / 1024).toFixed(1)} KiB, 20 a second`);
  console.log(`received by all: ${(total('messages') / options.seconds).toFixed(0)} messages/s, ${mib(total('bytes') / options.seconds)} MiB/s`);
  console.log(`latency [ms]: median ${percentile(latencies, 0.5).toFixed(1)}, 95% ${percentile(latencies, 0.95).toFixed(1)}, 99% ${percentile(latencies, 0.99).toFixed(1)}, longest ${percentile(latencies, 1).toFixed(1)}`);
  console.log(`server: processor ${after.cpuPercent.toFixed(0)}% of a core, delay of its loop (99%) ${after.loopP99Ms.toFixed(1)} ms`);
  console.log(`server memory [MiB], 5 s after the start and at the end: rss ${mib(before.rss)} -> ${mib(after.rss)}, heap ${mib(before.heapUsed)} -> ${mib(after.heapUsed)}, buffers ${mib(before.arrayBuffers)} -> ${mib(after.arrayBuffers)}`);
  console.log(`connections closed: ${results.flatMap((result) => result.closed).join(', ') || 'none'}`);
}

// a process made by another ends with it
process.once('disconnect', () => process.exit());
if (process.env.LOAD_ROLE === 'server') {
  await runServer();
} else if (process.env.LOAD_ROLE === 'clients') {
  await runClients();
} else {
  await main();
}
