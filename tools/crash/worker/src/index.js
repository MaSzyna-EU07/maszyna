// The crash report server of MaSzyna, eu07.ingest/1, as a Cloudflare Worker over an R2 bucket: the same protocol as
// tools/crash/server/ingest_server.py (see there for the routes), for when the reports should not depend on one machine.
//
// Bindings (wrangler.toml): CRASHES (R2 bucket), MAINTAINER_TOKEN and CI_TOKEN (secrets), optionally REPORT_LIMITER
// and INSTALL_LIMITER (rate limiting bindings). Without the limiters the bucket's own limits are the only ones.
//
// R2 layout: reports/<yyyy-mm>/<crash id>.zip, notes/<yyyy-mm>/<crash id>.json, index/<short id>, symbols/..., builds/...

import { checkPackage, PackageError } from "./package.js";

export const PROTOCOL = "eu07.ingest/1";
const UUID = /^[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$/;
const SHORT_ID = /^MSZ-[0-9A-HJKMNP-TV-Z]{5}-[0-9A-HJKMNP-TV-Z]{5}$/;
const SYMBOL_PATH = /^[A-Za-z0-9._+-]+\/[A-Fa-f0-9]+\/[A-Za-z0-9._+-]+$/;
const BUILD_NAME = /^[A-Za-z0-9._-]+\.json$/;
const MAX_PACKAGE = 32 * 1024 * 1024;
const MAX_SYMBOL = 100 * 1024 * 1024; // the request body limit of the Workers plans; larger PDBs go to R2 directly

function answer(status, payload, headers = {}) {
  return new Response(JSON.stringify(payload), {
    status,
    headers: { "Content-Type": "application/json", "X-EU07-Protocol": PROTOCOL, ...headers },
  });
}

function refuse(status, reason) {
  return answer(status, { error: reason });
}

async function sameToken(given, token) {
  if (!token) {
    return false;
  }
  const encoder = new TextEncoder();
  const [left, right] = await Promise.all([
    crypto.subtle.digest("SHA-256", encoder.encode(given)),
    crypto.subtle.digest("SHA-256", encoder.encode(`Bearer ${token}`)),
  ]);
  const a = new Uint8Array(left);
  const b = new Uint8Array(right);
  let difference = 0;
  for (let index = 0; index < a.length; index += 1) {
    difference |= a[index] ^ b[index];
  }
  return difference === 0;
}

async function hashed(text) {
  const digest = await crypto.subtle.digest("SHA-256", new TextEncoder().encode(`eu07:${text}`));
  return [...new Uint8Array(digest).slice(0, 12)].map((byte) => byte.toString(16).padStart(2, "0")).join("");
}

async function allowed(limiter, key) {
  if (!limiter) {
    return true;
  }
  const { success } = await limiter.limit({ key: await hashed(key) });
  return success;
}

async function readBody(request, limit) {
  const length = request.headers.get("Content-Length");
  if (length !== null && Number(length) > limit) {
    return { refusal: refuse(413, `at most ${limit} bytes`) };
  }
  const body = new Uint8Array(await request.arrayBuffer());
  if (body.length > limit) {
    return { refusal: refuse(413, `at most ${limit} bytes`) };
  }
  return { body };
}

function month(now) {
  return new Date(now).toISOString().slice(0, 7);
}

async function findReport(bucket, crashId) {
  const listed = await bucket.list({ prefix: "notes/", include: [] });
  const found = listed.objects.find((object) => object.key.endsWith(`/${crashId}.json`));
  return found ? found.key.replace(/^notes\//, "reports/").replace(/\.json$/, ".zip") : null;
}

async function resolve(bucket, reportId) {
  if (UUID.test(reportId)) {
    return reportId;
  }
  if (SHORT_ID.test(reportId)) {
    const index = await bucket.get(`index/${reportId}`);
    return index ? (await index.text()).trim() : null;
  }
  return null;
}

async function putReport(request, env, crashId, now) {
  if (!UUID.test(crashId)) {
    return refuse(400, "the crash id is a version 4 UUID");
  }
  const address = request.headers.get("CF-Connecting-IP") ?? "unknown";
  if (!(await allowed(env.REPORT_LIMITER, `address:${address}`))) {
    return refuse(429, "too many reports from here, try later");
  }
  const { body, refusal } = await readBody(request, MAX_PACKAGE);
  if (refusal) {
    return refusal;
  }
  let report;
  try {
    report = await checkPackage(body, crashId);
  } catch (error) {
    if (error instanceof PackageError) {
      return refuse(400, error.message);
    }
    throw error;
  }
  const install = String(report.install_id ?? "");
  if (install && !(await allowed(env.INSTALL_LIMITER, `install:${install}`))) {
    return refuse(429, "too many reports from this installation today");
  }
  const received = Math.floor(now / 1000);
  const shortId = typeof report.short_id === "string" && SHORT_ID.test(report.short_id) ? report.short_id : null;
  if (await findReport(env.CRASHES, crashId)) {
    return answer(200, { crash_id: crashId, short_id: shortId, received_unix: received, stored: false });
  }
  const folder = month(now);
  await env.CRASHES.put(`reports/${folder}/${crashId}.zip`, body, { httpMetadata: { contentType: "application/zip" } });
  const note = { crash_id: crashId, short_id: shortId, install_id: install || null, received_unix: received, bytes: body.length };
  await env.CRASHES.put(`notes/${folder}/${crashId}.json`, JSON.stringify(note));
  if (shortId) {
    await env.CRASHES.put(`index/${shortId}`, crashId);
  }
  return answer(201, { crash_id: crashId, short_id: shortId, received_unix: received, stored: true });
}

async function getReport(env, reportId) {
  const crashId = await resolve(env.CRASHES, reportId);
  const key = crashId ? await findReport(env.CRASHES, crashId) : null;
  const object = key ? await env.CRASHES.get(key) : null;
  if (!object) {
    return refuse(404, "no such report");
  }
  return new Response(object.body, { headers: { "Content-Type": "application/zip", "X-EU07-Protocol": PROTOCOL } });
}

async function listReports(env, since) {
  const notes = [];
  let cursor;
  do {
    const listed = await env.CRASHES.list({ prefix: "notes/", cursor });
    for (const object of listed.objects) {
      const note = await (await env.CRASHES.get(object.key)).json();
      if (note.received_unix >= since) {
        notes.push(note);
      }
    }
    cursor = listed.truncated ? listed.cursor : undefined;
  } while (cursor);
  notes.sort((left, right) => left.received_unix - right.received_unix);
  return answer(200, { reports: notes });
}

async function putFile(request, env, area, relative, pattern) {
  if (!pattern.test(relative)) {
    return refuse(400, "not a path of the store");
  }
  const { body, refusal } = await readBody(request, MAX_SYMBOL);
  if (refusal) {
    return refusal;
  }
  await env.CRASHES.put(`${area}/${relative}`, body);
  return answer(201, { stored: `${area}/${relative}` });
}

async function getFile(env, area, relative, pattern, head) {
  if (!pattern.test(relative)) {
    return refuse(404, "not a path of the store");
  }
  let object = await env.CRASHES.get(`${area}/${relative}`);
  if (!object && area === "symbols") {
    const [name, ident, file] = relative.split("/");
    object = await env.CRASHES.get(`${area}/${name}/${ident.toUpperCase()}/${file}`);
  }
  if (!object) {
    return refuse(404, "not in the store");
  }
  return new Response(head ? null : object.body, {
    headers: { "Content-Type": "application/octet-stream", "Cache-Control": "public, max-age=86400", "X-EU07-Protocol": PROTOCOL },
  });
}

export async function handle(request, env, now = Date.now()) {
  const url = new URL(request.url);
  const path = decodeURIComponent(url.pathname);
  const authorization = request.headers.get("Authorization") ?? "";
  const maintainer = () => sameToken(authorization, env.MAINTAINER_TOKEN);
  const ci = () => sameToken(authorization, env.CI_TOKEN);

  if (request.method === "GET" && path === "/v1/health") {
    return answer(200, { protocol: PROTOCOL, status: "ok" });
  }
  if (request.method === "PUT" && path.startsWith("/v1/reports/")) {
    return putReport(request, env, path.slice("/v1/reports/".length), now);
  }
  if (request.method === "GET" && (path === "/v1/reports" || path.startsWith("/v1/reports/"))) {
    if (!(await maintainer())) {
      return refuse(401, "maintainers only");
    }
    if (path === "/v1/reports") {
      const since = Number.parseInt(url.searchParams.get("since") ?? "0", 10);
      return listReports(env, Number.isFinite(since) ? since : 0);
    }
    return getReport(env, path.slice("/v1/reports/".length));
  }
  for (const [area, pattern] of [["symbols", SYMBOL_PATH], ["builds", BUILD_NAME]]) {
    if (path.startsWith(`/v1/${area}/`) && (request.method === "PUT" || request.method === "HEAD")) {
      if (!(await ci())) {
        return refuse(401, "token required");
      }
      const relative = path.slice(`/v1/${area}/`.length);
      return request.method === "PUT"
        ? putFile(request, env, area, relative, pattern)
        : getFile(env, area, relative, pattern, true);
    }
    if (path.startsWith(`/${area}/`) && (request.method === "GET" || request.method === "HEAD")) {
      return getFile(env, area, path.slice(`/${area}/`.length), pattern, request.method === "HEAD");
    }
  }
  return refuse(404, "no such route");
}

export async function purge(env, days, now = Date.now()) {
  const limit = Math.floor(now / 1000) - days * 86400;
  let removed = 0;
  let cursor;
  do {
    const listed = await env.CRASHES.list({ prefix: "notes/", cursor });
    for (const object of listed.objects) {
      const note = await (await env.CRASHES.get(object.key)).json();
      if (note.received_unix >= limit) {
        continue;
      }
      const keys = [object.key, object.key.replace(/^notes\//, "reports/").replace(/\.json$/, ".zip")];
      if (note.short_id) {
        keys.push(`index/${note.short_id}`);
      }
      await env.CRASHES.delete(keys);
      removed += 1;
    }
    cursor = listed.truncated ? listed.cursor : undefined;
  } while (cursor);
  return removed;
}

export default {
  fetch(request, env) {
    return handle(request, env);
  },
  // the retention, once a day (the cron in wrangler.toml)
  scheduled(_controller, env, context) {
    context.waitUntil(purge(env, Number(env.RETENTION_DAYS ?? 90)));
  },
};
