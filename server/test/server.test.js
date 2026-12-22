import test from 'node:test';
import assert from 'node:assert/strict';
import { validateClientMessage, sanitizeState, isSafeRelativePath } from '../src/protocol.js';
import { RoomManager } from '../src/rooms.js';
import { hashPassword, verifyPassword } from '../src/cryptoUtil.js';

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
          pos: [10, 0, 20],
          front: [0, 0, 1],
          up: [0, 1, 0],
          left: [1, 0, 0],
          vel: -35.5,
          extraEvilField: 'drop-me',
        },
      ],
    })
  );
  assert.ok(valid);
  assert.equal(valid.vehicles.length, 1);
  assert.equal(valid.vehicles[0].vel, -35.5);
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

  // Prototype pollution key safety
  rooms.recordDispatcherLight('test.scn', '__proto__', 0, 1.0);
  const dState = rooms.getDispatcherState('test.scn');
  assert.equal(({}).polluted, undefined);
  assert.equal(dState.lights['__proto__']['0'], 1);

  // Vehicle ownership
  const c1 = rooms.claimConsistVehicles('test.scn', 'p1', [{ name: 'EU07-1', basedir: 'pkp', typename: 'eu07' }]);
  const c2 = rooms.claimConsistVehicles('test.scn', 'p2', [{ name: 'EU07-1', basedir: 'pkp', typename: 'eu07' }]);
  assert.equal(c1.length, 1);
  assert.equal(c2.length, 0);

  // Kick dispatcher notifies remaining driver of updated dispatcherCount: 0
  rooms.kickPlayer('p1', 'test');
  assert.equal(disp.kicked, true);
  assert.ok(sent.some((e) => e.id === 'p2' && e.msg.type === 'dispatcher_presence' && e.msg.count === 0));
});

test('async scrypt hashPassword and verifyPassword work', async () => {
  const hash = await hashPassword('supersecret');
  assert.equal(await verifyPassword('supersecret', hash), true);
  assert.equal(await verifyPassword('wrong', hash), false);
});
