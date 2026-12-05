// Checks a report package (.zip) the way ingest_server.py does, without a zip library: the central directory gives the
// names and sizes, report.json is read through DecompressionStream when it is deflated.

const NAMES = new Set(["report.json", "crash.upload.dmp", "log.txt"]);
const MAX_UNPACKED = 512 * 1024 * 1024;

export class PackageError extends Error {}

function entries(bytes) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  // the end of central directory record: at least 22 bytes from the end, a comment of at most 65535 after it
  let end = -1;
  for (let offset = bytes.length - 22; offset >= Math.max(0, bytes.length - 22 - 65535); offset -= 1) {
    if (view.getUint32(offset, true) === 0x06054b50) {
      end = offset;
      break;
    }
  }
  if (end < 0) {
    throw new PackageError("not a zip");
  }
  const count = view.getUint16(end + 10, true);
  let offset = view.getUint32(end + 16, true);
  const found = [];
  const decoder = new TextDecoder();
  for (let index = 0; index < count; index += 1) {
    if (offset + 46 > bytes.length || view.getUint32(offset, true) !== 0x02014b50) {
      throw new PackageError("not a zip");
    }
    const nameLength = view.getUint16(offset + 28, true);
    const extraLength = view.getUint16(offset + 30, true);
    const commentLength = view.getUint16(offset + 32, true);
    found.push({
      name: decoder.decode(bytes.subarray(offset + 46, offset + 46 + nameLength)),
      method: view.getUint16(offset + 10, true),
      packed: view.getUint32(offset + 20, true),
      size: view.getUint32(offset + 24, true),
      local: view.getUint32(offset + 42, true),
    });
    offset += 46 + nameLength + extraLength + commentLength;
  }
  return { view, found };
}

async function contents(bytes, view, entry) {
  const local = entry.local;
  if (local + 30 > bytes.length || view.getUint32(local, true) !== 0x04034b50) {
    throw new PackageError("not a zip");
  }
  const start = local + 30 + view.getUint16(local + 26, true) + view.getUint16(local + 28, true);
  const packed = bytes.subarray(start, start + entry.packed);
  if (entry.method === 0) {
    return packed;
  }
  if (entry.method !== 8) {
    throw new PackageError("unsupported compression");
  }
  try {
    const stream = new Blob([packed]).stream().pipeThrough(new DecompressionStream("deflate-raw"));
    return new Uint8Array(await new Response(stream).arrayBuffer());
  } catch {
    throw new PackageError("a damaged entry");
  }
}

export async function checkPackage(bytes, crashId) {
  const { view, found } = entries(bytes);
  let unpacked = 0;
  for (const entry of found) {
    if (!NAMES.has(entry.name)) {
      throw new PackageError(`unexpected entry ${JSON.stringify(entry.name)}`);
    }
    unpacked += entry.size;
  }
  if (unpacked > MAX_UNPACKED) {
    throw new PackageError("unpacks too large");
  }
  const reportEntry = found.find((entry) => entry.name === "report.json");
  if (!reportEntry) {
    throw new PackageError("no report.json");
  }
  let report;
  try {
    report = JSON.parse(new TextDecoder("utf-8", { fatal: true }).decode(await contents(bytes, view, reportEntry)));
  } catch (error) {
    if (error instanceof PackageError) {
      throw error;
    }
    throw new PackageError("report.json is no JSON");
  }
  if (typeof report !== "object" || report === null || !String(report.schema ?? "").startsWith("eu07.crash/")) {
    throw new PackageError("report.json is no eu07.crash report");
  }
  if (report.crash_id !== crashId) {
    throw new PackageError("report.json names another crash");
  }
  const dumpEntry = found.find((entry) => entry.name === "crash.upload.dmp");
  if (dumpEntry) {
    const dump = await contents(bytes, view, dumpEntry);
    if (dump.length < 4 || dump[0] !== 0x4d || dump[1] !== 0x44 || dump[2] !== 0x4d || dump[3] !== 0x50) {
      throw new PackageError("crash.upload.dmp is no minidump");
    }
  }
  return report;
}
