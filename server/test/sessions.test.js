/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// What honest players do in a normal evening, minutes of it at a time (see simulation.js): nobody may be refused more than for a
// moment, and nobody disconnected by the server.

import test from 'node:test';
import assert from 'node:assert/strict';
import { MAX_PLAYERS_PER_ROOM } from '../src/limits.js';
import { Player, Train, World } from './simulation.js';

const kmh = (value) => value / 3.6;

// A player driving a train and a dispatcher who sees it.
async function startDriving(t, { train = new Train('eu07', 10), settings = {}, frameMs = 16 } = {}) {
  const world = new World(t, ['Jan', 'Disp']);
  const observer = new Player(world, 'Disp');
  const driver = new Player(world, 'Jan');
  Object.assign(driver, { settings, frameMs });
  Object.assign(driver.line, settings);
  observer.play();
  await world.clock.run(11);
  driver.play(train);
  await world.clock.run(1);
  assert.ok(observer.of('player_state').length > 0);
  return { world, observer, driver, train };
}

function assertUntroubled({ observer, driver }, longestGap) {
  assert.deepEqual(driver.closes, []);
  assert.deepEqual(driver.of('rejected'), []);
  assert.ok(observer.longestGap(driver) <= longestGap, `${observer.longestGap(driver)} s without a state`);
}

test('the scenery loads for minutes, and the game freezes for seconds while it runs', async (t) => {
  const world = new World(t, ['Jan', 'Disp', 'Ola']);
  const observer = new Player(world, 'Disp');
  const other = new Player(world, 'Ola');
  observer.play();
  const driver = new Player(world, 'Jan');
  await world.clock.run(1);
  other.play(new Train('other', 10));
  await world.clock.run(180);
  const sentWhileLoading = driver.of('player_state').length;
  assert.ok(sentWhileLoading > 100 && sentWhileLoading < 250, 'few states while nothing reads them');

  const train = new Train('eu07', 10);
  driver.play(train);
  train.target = kmh(120);
  for (const seconds of [3, 8, 20, 5]) {
    await world.clock.run(40);
    driver.freeze(seconds);
  }
  await world.clock.run(40);
  assertUntroubled({ observer, driver }, 20.5);
  assert.ok(driver.of('player_state').length > sentWhileLoading + 3000);
});

test('200 km/h over a line that loses packets and stalls', async (t) => {
  const session = await startDriving(t, { settings: { loss: 0.02, jitterMs: 80 } });
  const { world, driver, train, observer } = session;
  train.target = kmh(200);
  await world.clock.run(120);
  for (const seconds of [2, 6, 12, 25]) {
    driver.line.stall(seconds);
    await world.clock.run(45);
  }
  train.target = 0;
  driver.line.stall(20); // while it brakes
  await world.clock.run(60);
  train.target = kmh(200);
  driver.line.stall(28); // while it speeds up
  await world.clock.run(60);
  assertUntroubled(session, 30);
  const [last] = observer.of('player_state').at(-1).vehicles;
  assert.ok(Math.hypot(...last.pos.map((n, i) => n - train.states()[0].pos[i])) < 60, 'where the train is');
});

test('a slow computer, 5 frames a second', async (t) => {
  const session = await startDriving(t, { frameMs: 200, settings: { loss: 0.02 } });
  session.train.target = kmh(160);
  for (let i = 0; i < 6; i++) {
    session.driver.line.stall(10);
    await session.world.clock.run(30);
  }
  assertUntroubled(session, 13);
});

test('64 wagons, also after a stall of 25 s', async (t) => {
  const session = await startDriving(t, { train: new Train('coal', 64, { length: 14 }) });
  session.train.target = kmh(80);
  await session.world.clock.run(60);
  session.driver.line.stall(25);
  await session.world.clock.run(60);
  assertUntroubled(session, 26);
});

test('coupling and uncoupling for minutes', async (t) => {
  const { world, observer, driver, train: loco } = await startDriving(t, { train: new Train('loco', 1) });
  const wagons = new Train('wagon', 12).vehicles;
  for (let i = 0; i < 40; i++) {
    // a wagon more or less every 3 s, now and then two changes at once
    loco.vehicles = [loco.vehicles[0], ...wagons.slice(0, (i * 5) % 13)];
    loco.target = kmh(i % 2 ? 15 : 5);
    await world.clock.run(0.1);
    if (i % 4 === 0) loco.vehicles = loco.vehicles.slice(0, 1);
    await world.clock.run(2.9);
  }
  await world.clock.run(4);
  assertUntroubled({ observer, driver }, 1);
  const names = (vehicles) => vehicles.map(({ name }) => name);
  assert.deepEqual(names(observer.of('player_consist').at(-1).vehicles), names(loco.vehicles));
  assert.deepEqual(names(observer.of('player_state').at(-1).vehicles), names(loco.vehicles));
});

test('taking another train, somewhere else, once a minute', async (t) => {
  const { world, observer, driver } = await startDriving(t);
  for (let i = 1; i <= 12; i++) {
    driver.train = new Train(`train${i}`, 20, { kind: i % 2 ? 'coal' : 'tank', metres: i * 15000 });
    driver.train.target = kmh(100);
    await world.clock.run(60);
  }
  assertUntroubled({ observer, driver }, 1);
  assert.equal(observer.of('player_state').at(-1).vehicles[0].name, 'train12-0');
});

test('long trains of ever new vehicles: the last one shows a while later, by itself', async (t) => {
  const { world, observer, driver } = await startDriving(t);
  for (let i = 1; i <= 5; i++) {
    driver.train = new Train(`train${i}`, 64, { metres: i * 5000 });
    driver.train.vehicles.forEach((vehicle, k) => {
      vehicle.typename = `museum${i}_${k}`;
    });
    await world.clock.run(10);
  }
  assert.deepEqual(driver.of('rejected').map(({ what, reason }) => [what, reason]), [['consist', 'vehicles']]);
  await world.clock.run(180);
  assert.equal(observer.of('player_state').at(-1).vehicles[0].name, 'train5-0');
  assert.deepEqual(driver.closes, []);
});

test('a laptop that sleeps for a second, a minute and an hour', async (t) => {
  const { world, observer, driver, train } = await startDriving(t);
  train.target = kmh(100);
  for (const seconds of [1, 60, 3600]) {
    await world.clock.run(30);
    driver.sleep(seconds);
    await world.clock.run(seconds + 7);
    assert.equal(driver.isIn, true, `after ${seconds} s`);
  }
  await world.clock.run(30);
  assert.deepEqual(driver.closes, [1006, 1006, 1006], 'the line, never the server');
  assert.deepEqual(driver.of('rejected'), []);
  assert.ok(observer.of('player_state').at(-1).at > world.clock.ms - 200);
});

test('a line that drops every minute, in a full room', async (t) => {
  const others = Array.from({ length: MAX_PLAYERS_PER_ROOM - 2 }, (_, i) => `player${i}`);
  const world = new World(t, ['Jan', 'Disp', ...others]);
  for (const [i, login] of others.entries()) new Player(world, login, { address: `10.1.0.${i}` });
  const observer = new Player(world, 'Disp');
  const driver = new Player(world, 'Jan');
  await world.clock.run(2);
  const train = new Train('eu07', 10);
  driver.play(train);
  train.target = kmh(200);
  for (let i = 0; i < 10; i++) {
    await world.clock.run(60);
    driver.drop();
    await world.clock.run(6);
    assert.equal(driver.isIn, true);
  }
  assert.deepEqual([driver.of('rejected'), driver.of('kicked'), driver.of('auth_error')], [[], [], []]);
  assert.ok(observer.longestGap(driver) < 7);
});

test('the line of the server drops for all: the switches the dispatcher set are still there', async (t) => {
  const world = new World(t, ['Jan', 'Disp', 'Ola']);
  const [dispatcher, driver] = [new Player(world, 'Disp'), new Player(world, 'Jan')];
  await world.clock.run(1);
  dispatcher.send({ type: 'dispatcher_event', event: 'zwr1+' });
  await world.clock.run(60);
  for (const player of [dispatcher, driver]) player.drop();
  await world.clock.run(60);
  assert.deepEqual([dispatcher.isIn, driver.isIn], [true, true]);
  assert.equal(driver.of('dispatcher_event').length, 1, 'not run twice');
  const late = new Player(world, 'Ola');
  await world.clock.run(1);
  assert.deepEqual(late.of('dispatcher_event').map(({ event }) => event), ['zwr1+']);
  assert.equal(world.rooms.rooms.size, 1);
});

test('30 pupils behind the one address of a school, when the server has just started again', async (t) => {
  const pupils = Array.from({ length: 30 }, (_, i) => `pupil${i}`);
  const world = new World(t, pupils);
  const careless = pupils.slice(0, 4).map((login) => new Player(world, login, { password: 'forgotten' }));
  await world.clock.run(1);
  assert.deepEqual(careless.map((player) => player.of('auth_error')[0].code), careless.map(() => 'bad_credentials'));
  const players = pupils.map((login) => new Player(world, login));
  await world.clock.run(15);
  assert.deepEqual(players.filter((player) => !player.isIn).map(({ login }) => login), []);
  assert.ok(Math.max(...players.map(({ attempts }) => attempts)) <= 3);
});

test('two brothers at home drive side by side', async (t) => {
  const world = new World(t, ['Jan', 'Ola']);
  const players = ['Jan', 'Ola'].map((login) => new Player(world, login, { address: '192.0.2.5' }));
  await world.clock.run(1);
  players.forEach((player, i) => {
    player.play(new Train(`train${i}`, 10, { metres: i * 30 }));
    player.train.target = kmh(120);
  });
  await world.clock.run(120);
  const [jan, ola] = players;
  assertUntroubled({ observer: jan, driver: ola }, 0.5);
  assertUntroubled({ observer: ola, driver: jan }, 0.5);
});

test('the clock of the server is set while people play', async (t) => {
  const session = await startDriving(t);
  session.train.target = kmh(160);
  for (const hours of [-2, 26, -8760]) {
    await session.world.clock.run(30);
    session.world.clock.wall += hours * 3600 * 1000;
    session.driver.send({ type: 'chat', text: 'jadę' });
  }
  await session.world.clock.run(60);
  assertUntroubled(session, 0.5);
  assert.equal(session.observer.of('chat').length, 3);
});
