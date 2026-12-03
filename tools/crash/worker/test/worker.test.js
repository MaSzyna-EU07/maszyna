// node --test tools/crash/worker/test — the Worker against an R2 bucket kept in memory.

import assert from "node:assert/strict";
import { randomUUID } from "node:crypto";
import { test } from "node:test";
import { deflateRawSync } from "node:zlib";

import { handle, purge } from "../src/index.js";

class MemoryBucket {
  constructor() {
    this.objects = new Map();
  }
  async put(key, value) {
    this.objects.set(key, typeof value === "string" ? new TextEncoder().encode(value) : new Uint8Array(value));
  }
  async get(key) {
    const value = this.objects.get(key);
    if (!value) {
      return null;
    }
    return { body: value, text: async () => new TextDecoder().decode(value), json: async () => JSON.parse(new TextDecoder().decode(value)) };
  }
  async delete(keys) {
    for (const key of [keys].flat()) {
      this.objects.delete(key);
    }
  }
  async list({ prefix }) {
    const objects = [...this.objects.keys()].filter((key) => key.startsWith(prefix)).sort().map((key) => ({ key }));
    return { objects, truncated: false };
  }
}

class Limiter {
  constructor(limit) {
    this.limit_ = limit;
    this.counts = new Map();
  }
  async limit({ key }) {
    const count = (this.counts.get(key) ?? 0) + 1;
    this.counts.set(key, count);
    return { success: count <= this.limit_ };
  }
}

// a zip writer for the tests: deflated or stored entries, enough for the checks
function zip(files, deflate = true) {
  const encoder = new TextEncoder();
  const locals = [];
  const centrals = [];
  let offset = 0;
  for (const [name, content] of Object.entries(files)) {
    const raw = typeof content === "string" ? encoder.encode(content) : content;
    const packed = deflate ? new Uint8Array(deflateRawSync(raw)) : raw;
    const nameBytes = encoder.encode(name);
    const local = new Uint8Array(30 + nameBytes.length + packed.length);
    const lv = new DataView(local.buffer);
    lv.setUint32(0, 0x04034b50, true);
    lv.setUint16(8, deflate ? 8 : 0, true);
    lv.setUint32(18, packed.length, true);
    lv.setUint32(22, raw.length, true);
    lv.setUint16(26, nameBytes.length, true);
    local.set(nameBytes, 30);
    local.set(packed, 30 + nameBytes.length);
    const central = new Uint8Array(46 + nameBytes.length);
    const cv = new DataView(central.buffer);
    cv.setUint32(0, 0x02014b50, true);
    cv.setUint16(10, deflate ? 8 : 0, true);
    cv.setUint32(20, packed.length, true);
    cv.setUint32(24, raw.length, true);
    cv.setUint16(28, nameBytes.length, true);
    cv.setUint32(42, offset, true);
    central.set(nameBytes, 46);
    locals.push(local);
    centrals.push(central);
    offset += local.length;
  }
  const centralSize = centrals.reduce((sum, part) => sum + part.length, 0);
  const end = new Uint8Array(22);
  const ev = new DataView(end.buffer);
  ev.setUint32(0, 0x06054b50, true);
  ev.setUint16(8, centrals.length, true);
  ev.setUint16(10, centrals.length, true);
  ev.setUint32(12, centralSize, true);
  ev.setUint32(16, offset, true);
  return new Uint8Array(Buffer.concat([...locals, ...centrals, end]));
}

function minidump() {
  const dump = new Uint8Array(64);
  dump.set([0x4d, 0x44, 0x4d, 0x50]);
  return dump;
}

function pack(crashId, { shortId = "MSZ-ABCDE-FGHJK", install = "install-1", dump = minidump(), deflate = true } = {}) {
  const report = JSON.stringify({ schema: "eu07.crash/1", crash_id: crashId, short_id: shortId, install_id: install });
  return zip({ "report.json": report, "crash.upload.dmp": dump, "log.txt": "a log\n" }, deflate);
}

function environment() {
  return {
    CRASHES: new MemoryBucket(),
    MAINTAINER_TOKEN: "maintainer",
    CI_TOKEN: "ci",
    REPORT_LIMITER: new Limiter(5),
    INSTALL_LIMITER: new Limiter(3),
  };
}

function call(env, method, path, { body, token, address = "203.0.113.7" } = {}) {
  const headers = { "CF-Connecting-IP": address };
  if (token) {
    headers.Authorization = `Bearer ${token}`;
  }
  return handle(new Request(`https://crash.example${path}`, { method, body, headers }), env);
}

test("a report is stored once and read back by both ids", async () => {
  const env = environment();
  const crashId = randomUUID();
  const body = pack(crashId);
  let response = await call(env, "PUT", `/v1/reports/${crashId}`, { body });
  assert.equal(response.status, 201);
  assert.equal((await response.json()).stored, true);
  response = await call(env, "PUT", `/v1/reports/${crashId}`, { body });
  assert.equal(response.status, 200);
  assert.equal((await response.json()).stored, false);
  for (const id of [crashId, "MSZ-ABCDE-FGHJK"]) {
    response = await call(env, "GET", `/v1/reports/${id}`, { token: "maintainer" });
    assert.equal(response.status, 200);
    assert.deepEqual(new Uint8Array(await response.arrayBuffer()), body);
  }
});

test("stored entries pass as well as deflated ones", async () => {
  const env = environment();
  const crashId = randomUUID();
  assert.equal((await call(env, "PUT", `/v1/reports/${crashId}`, { body: pack(crashId, { deflate: false }) })).status, 201);
});

test("reading reports needs the maintainer token", async () => {
  const env = environment();
  const crashId = randomUUID();
  await call(env, "PUT", `/v1/reports/${crashId}`, { body: pack(crashId) });
  assert.equal((await call(env, "GET", `/v1/reports/${crashId}`)).status, 401);
  assert.equal((await call(env, "GET", `/v1/reports/${crashId}`, { token: "ci" })).status, 401);
  const response = await call(env, "GET", "/v1/reports?since=0", { token: "maintainer" });
  assert.deepEqual((await response.json()).reports.map((note) => note.crash_id), [crashId]);
});

test("packages that don't pass are refused", async () => {
  const env = environment();
  const crashId = randomUUID();
  const cases = {
    "not a uuid": ["/v1/reports/not-an-id", pack(crashId)],
    "not a zip": [`/v1/reports/${crashId}`, new TextEncoder().encode("plain bytes, not a zip at all")],
    "another crash": [`/v1/reports/${crashId}`, pack(randomUUID())],
    "no minidump": [`/v1/reports/${crashId}`, pack(crashId, { dump: new TextEncoder().encode("ELF!") })],
    "foreign entry": [`/v1/reports/${crashId}`, zip({ "report.json": "{}", "../escape.txt": "x" })],
    "no json": [`/v1/reports/${crashId}`, zip({ "report.json": "{nope" })],
  };
  for (const [name, [path, body]] of Object.entries(cases)) {
    const response = await call(env, "PUT", path, { body });
    assert.equal(response.status, 400, name);
  }
  assert.equal([...env.CRASHES.objects.keys()].length, 0);
});

test("uploads are limited per installation and per address", async () => {
  const env = environment();
  const statuses = [];
  for (let index = 0; index < 4; index += 1) {
    const crashId = randomUUID();
    statuses.push((await call(env, "PUT", `/v1/reports/${crashId}`, { body: pack(crashId, { shortId: null }) })).status);
  }
  assert.deepEqual(statuses, [201, 201, 201, 429]);
  const more = [];
  for (let index = 0; index < 2; index += 1) {
    const crashId = randomUUID();
    more.push((await call(env, "PUT", `/v1/reports/${crashId}`, { body: pack(crashId, { install: `other-${index}` }) })).status);
  }
  assert.deepEqual(more, [201, 429]);
});

test("the symbol store takes files from CI and gives them to anyone", async () => {
  const env = environment();
  const path = "eu07.pdb/0123456789ABCDEF0123456789ABCDEF1/eu07.sym";
  const body = new TextEncoder().encode("MODULE windows x86_64");
  assert.equal((await call(env, "PUT", `/v1/symbols/${path}`, { body })).status, 401);
  assert.equal((await call(env, "HEAD", `/v1/symbols/${path}`, { token: "ci" })).status, 404);
  assert.equal((await call(env, "PUT", `/v1/symbols/${path}`, { body, token: "ci" })).status, 201);
  assert.equal((await call(env, "HEAD", `/v1/symbols/${path}`, { token: "ci" })).status, 200);
  const response = await call(env, "GET", `/symbols/${path.replace("ABCDEF1", "abcdef1")}`);
  assert.equal(response.status, 200);
  assert.equal(await response.text(), "MODULE windows x86_64");
  for (const wrong of ["..%2F..%2Fetc%2Fpasswd", "eu07.pdb/xyz/eu07.sym", "a/b"]) {
    assert.equal((await call(env, "PUT", `/v1/symbols/${wrong}`, { body, token: "ci" })).status, 400, wrong);
  }
  assert.equal((await call(env, "PUT", "/v1/builds/run-1.json", { body: new TextEncoder().encode("{}"), token: "ci" })).status, 201);
  assert.equal(await (await call(env, "GET", "/builds/run-1.json")).text(), "{}");
});

test("the retention removes old reports with their short ids", async () => {
  const env = environment();
  const crashId = randomUUID();
  const long_ago = Date.now() - 100 * 86400 * 1000;
  await handle(new Request(`https://crash.example/v1/reports/${crashId}`, { method: "PUT", body: pack(crashId) }), env, long_ago);
  const recent = randomUUID();
  await call(env, "PUT", `/v1/reports/${recent}`, { body: pack(recent, { shortId: "MSZ-ZZZZZ-ZZZZZ", install: "two" }) });
  assert.equal(await purge(env, 90), 1);
  assert.equal((await call(env, "GET", "/v1/reports/MSZ-ABCDE-FGHJK", { token: "maintainer" })).status, 404);
  assert.equal((await call(env, "GET", "/v1/reports/MSZ-ZZZZZ-ZZZZZ", { token: "maintainer" })).status, 200);
});
