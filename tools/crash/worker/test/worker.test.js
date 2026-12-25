// node --test tools/crash/worker/test — the Worker against an R2 bucket kept in memory.

import assert from "node:assert/strict";
import { randomUUID } from "node:crypto";
import { test } from "node:test";
import { deflateRawSync } from "node:zlib";

import { handle, purge } from "../src/index.js";

// R2 as the Worker uses it: put, get, head, delete, and a listing with each object's upload time. it counts the
// reads, as R2 bills them and a Worker has a limit of them per invocation
class MemoryBucket {
  constructor() {
    this.objects = new Map();
    this.reads = 0;
    this.now = () => Date.now();
    // R2 lists at most 1000 objects a page; fewer here, so the tests see the pages
    this.pageSize = 1000;
  }
  // with onlyIf If-None-Match: * it writes only where there is nothing yet, and gives null where there is
  async put(key, value, { onlyIf } = {}) {
    if (onlyIf?.get("If-None-Match") === "*" && this.objects.has(key)) {
      return null;
    }
    const bytes = typeof value === "string" ? new TextEncoder().encode(value) : new Uint8Array(value);
    this.objects.set(key, { bytes, uploaded: new Date(this.now()) });
    return { key };
  }
  async get(key) {
    this.reads += 1;
    const object = this.objects.get(key);
    if (!object) {
      return null;
    }
    const text = () => new TextDecoder().decode(object.bytes);
    return { body: object.bytes, uploaded: object.uploaded, text: async () => text(), json: async () => JSON.parse(text()) };
  }
  async head(key) {
    this.reads += 1;
    const object = this.objects.get(key);
    return object ? { key, uploaded: object.uploaded } : null;
  }
  async delete(keys) {
    for (const key of [keys].flat()) {
      this.objects.delete(key);
    }
  }
  async list({ prefix, cursor }) {
    this.reads += 1;
    const all = [...this.objects.entries()]
      .filter(([key]) => key.startsWith(prefix))
      .sort(([left], [right]) => left.localeCompare(right))
      .map(([key, object]) => ({ key, uploaded: object.uploaded }));
    const start = Number(cursor ?? 0);
    const objects = all.slice(start, start + this.pageSize);
    const truncated = start + this.pageSize < all.length;
    return { objects, truncated, cursor: truncated ? String(start + this.pageSize) : undefined };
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

// a zip writer for the tests: deflated or stored entries, enough for the checks. declared: unpacked sizes to write in place
// of the real ones, as a sender may
function zip(files, deflate = true, declared = {}) {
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
    lv.setUint32(22, declared[name] ?? raw.length, true);
    lv.setUint16(26, nameBytes.length, true);
    local.set(nameBytes, 30);
    local.set(packed, 30 + nameBytes.length);
    const central = new Uint8Array(46 + nameBytes.length);
    const cv = new DataView(central.buffer);
    cv.setUint32(0, 0x02014b50, true);
    cv.setUint16(10, deflate ? 8 : 0, true);
    cv.setUint32(20, packed.length, true);
    cv.setUint32(24, declared[name] ?? raw.length, true);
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

test("a report.json too large is refused before it is unpacked", async () => {
  const env = environment();
  const crashId = randomUUID();
  const report = JSON.stringify({ schema: "eu07.crash/1", crash_id: crashId, padding: " ".repeat(2 * 1024 * 1024) });
  const body = zip({ "report.json": report, "crash.upload.dmp": minidump() });
  assert.ok(body.length < 64 * 1024);
  assert.equal((await call(env, "PUT", `/v1/reports/${crashId}`, { body })).status, 400);
});

test("a report.json larger than its declared size is refused once it passes the limit", async () => {
  const env = environment();
  const crashId = randomUUID();
  const report = JSON.stringify({ schema: "eu07.crash/1", crash_id: crashId, padding: " ".repeat(64 * 1024 * 1024) });
  const body = zip({ "report.json": report, "crash.upload.dmp": minidump() }, true, { "report.json": 100 });
  assert.ok(body.length < 1024 * 1024);
  const response = await call(env, "PUT", `/v1/reports/${crashId}`, { body });
  assert.equal(response.status, 400);
  assert.match(await response.text(), /too large/);
});

test("a short id stays with the first report naming it", async () => {
  const env = environment();
  const first = randomUUID();
  const second = randomUUID();
  assert.equal((await call(env, "PUT", `/v1/reports/${first}`, { body: pack(first) })).status, 201);
  assert.equal((await call(env, "PUT", `/v1/reports/${second}`, { body: pack(second, { install: "two" }) })).status, 201);
  const response = await call(env, "GET", "/v1/reports/MSZ-ABCDE-FGHJK", { token: "maintainer" });
  assert.deepEqual(new Uint8Array(await response.arrayBuffer()), pack(first));
});

test("a short id stays with the first report naming it when two are uploaded at once", async () => {
  const env = environment();
  // both uploads look for the short id before either writes it, as two Workers at once can
  const head = env.CRASHES.head.bind(env.CRASHES);
  const waiting = [];
  const bothLooked = () => new Promise((resolve) => {
    waiting.push(resolve);
    if (waiting.length === 2) {
      waiting.forEach((release) => release());
    }
  });
  env.CRASHES.head = async (key) => {
    const found = await head(key);
    if (key.startsWith("index/")) {
      await bothLooked();
    }
    return found;
  };
  // the crash ids in the order they come to the short id: either of the two uploads may be the first
  const put = env.CRASHES.put.bind(env.CRASHES);
  const named = [];
  env.CRASHES.put = (key, value, options) => {
    if (key.startsWith("index/")) {
      named.push(value);
    }
    return put(key, value, options);
  };
  const one = randomUUID();
  const other = randomUUID();
  const packages = { [one]: pack(one), [other]: pack(other, { install: "two" }) };
  const uploads = await Promise.all([one, other].map((crashId) =>
    call(env, "PUT", `/v1/reports/${crashId}`, { body: packages[crashId] })));
  assert.deepEqual(uploads.map((upload) => upload.status), [201, 201]);
  assert.equal(named.length, 2);
  const response = await call(env, "GET", "/v1/reports/MSZ-ABCDE-FGHJK", { token: "maintainer" });
  assert.deepEqual(new Uint8Array(await response.arrayBuffer()), packages[named[0]]);
});

test("the dump is checked by its first bytes, unpacked no further", async () => {
  const env = environment();
  const crashId = randomUUID();
  const dump = new Uint8Array(64 * 1024 * 1024);
  dump.set([0x4d, 0x44, 0x4d, 0x50]);
  assert.equal((await call(env, "PUT", `/v1/reports/${crashId}`, { body: pack(crashId, { dump }) })).status, 201);
});

test("the retention removes old reports with their short ids", async () => {
  const env = environment();
  const crashId = randomUUID();
  const long_ago = Date.now() - 100 * 86400 * 1000;
  // R2 keeps the time an object was uploaded: the report's objects as of then
  env.CRASHES.now = () => long_ago;
  await handle(new Request(`https://crash.example/v1/reports/${crashId}`, { method: "PUT", body: pack(crashId) }), env, long_ago);
  env.CRASHES.now = () => Date.now();
  const recent = randomUUID();
  await call(env, "PUT", `/v1/reports/${recent}`, { body: pack(recent, { shortId: "MSZ-ZZZZZ-ZZZZZ", install: "two" }) });
  assert.equal(await purge(env, 90), 1);
  assert.equal((await call(env, "GET", "/v1/reports/MSZ-ABCDE-FGHJK", { token: "maintainer" })).status, 404);
  assert.equal((await call(env, "GET", "/v1/reports/MSZ-ZZZZZ-ZZZZZ", { token: "maintainer" })).status, 200);
  // its id is gone too: the same crash may come again as a new report
  assert.equal((await call(env, "PUT", `/v1/reports/${crashId}`, { body: pack(crashId), address: "198.51.100.1" })).status, 201);
});

test("an upload reads the same few objects however many reports the bucket holds", async () => {
  const reads = async (stored) => {
    const env = environment();
    env.CRASHES.pageSize = 5;
    env.REPORT_LIMITER = new Limiter(1000);
    env.INSTALL_LIMITER = new Limiter(1000);
    for (let index = 0; index < stored; index += 1) {
      const crashId = randomUUID();
      await call(env, "PUT", `/v1/reports/${crashId}`, { body: pack(crashId, { shortId: null, install: `install-${index}` }) });
    }
    env.CRASHES.reads = 0;
    const crashId = randomUUID();
    assert.equal((await call(env, "PUT", `/v1/reports/${crashId}`, { body: pack(crashId) })).status, 201);
    return env.CRASHES.reads;
  };
  assert.equal(await reads(40), await reads(1));
});

test("the list of reports since a time reads only the notes uploaded since", async () => {
  const env = environment();
  env.CRASHES.now = () => Date.now() - 10 * 86400 * 1000;
  for (const install of ["one", "two", "three"]) {
    const crashId = randomUUID();
    await call(env, "PUT", `/v1/reports/${crashId}`, { body: pack(crashId, { shortId: null, install }) });
  }
  env.CRASHES.now = () => Date.now();
  const recent = randomUUID();
  await call(env, "PUT", `/v1/reports/${recent}`, { body: pack(recent, { shortId: null, install: "four" }) });
  env.CRASHES.reads = 0;
  const since = Math.floor(Date.now() / 1000) - 86400;
  const response = await call(env, "GET", `/v1/reports?since=${since}`, { token: "maintainer" });
  assert.deepEqual((await response.json()).reports.map((note) => note.crash_id), [recent]);
  // the listing, and the one note uploaded since
  assert.equal(env.CRASHES.reads, 2);
});
