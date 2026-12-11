// End-to-end test of the relay with the web panel's own ZIP writer, an
// in-memory KV and a fake GitHub API.   node relay/test_worker.mjs
import fs from "node:fs";
import path from "node:path";
import crypto from "node:crypto";
import { fileURLToPath } from "node:url";

const here = path.dirname(fileURLToPath(import.meta.url));
const worker = (await import(path.join(here, "worker.js"))).default;

// the panel's bundle code (web/index.html), from its section marker to the status snapshot
const html = fs.readFileSync(path.join(here, "..", "web", "index.html"), "utf8");
const a = html.indexOf("// ---------------------------------------------------------------- report bundle");
const b = html.indexOf("// the plugin's status, field by field");
const panel = (0, eval)(html.slice(a, b) + "\n;({ crc32, sha256hex, zipStore, scrubStr, scrubJson, secretHits })");
const powSrc = /async function proofOfWork[\s\S]*?\n}\n/.exec(html)[0];
const enc8 = s => new TextEncoder().encode(s);
const proofOfWork = (0, eval)(`(sha256hex, enc8) => { const R = { gen: 0 }, REPORT_POW_MAX = 1 << 25; ${powSrc}; return (c, b) => proofOfWork(c, b, 0); }`)(panel.sha256hex, enc8);

let fails = 0, n = 0;
const ok = (c, msg) => { n++; if (!c) { fails++; console.log("FAIL", msg); } };

// ------------------------------------------------------------ panel crypto
for (const len of [0, 1, 55, 56, 64, 65, 1000, 100000]) {
  const buf = crypto.randomBytes(len);
  ok(panel.sha256hex(new Uint8Array(buf)) === crypto.createHash("sha256").update(buf).digest("hex"), "sha256 " + len);
}
ok(panel.crc32(enc8("123456789")) === 0xCBF43926, "crc32");
const sc = panel.scrubStr("/home/pi/printer_data/a.stdata http://192.168.1.5:7125/x 10.0.0.7 /root/a /rootfs v0.13.0-809");
ok(!/\/home\/pi|192\.168|10\.0\.0|http/.test(sc) && sc.includes("~/printer_data") && sc.includes("/rootfs") && sc.includes("v0.13.0"), "scrubStr " + sc);
const sj = panel.scrubJson({ runs: [{ stdata: "/home/pi/x/v.stdata" }], wobblescope: { url: "http://h", version: "1" }, x: 1.5 });
ok(sj.runs[0].stdata === "v.stdata" && !("url" in sj.wobblescope) && sj.x === 1.5, "scrubJson");
const sc2 = panel.scrubStr("fe80::1:2:3:4 b8:27:eb:12:34:56 serial: /dev/serial/by-id/usb-Klipper_stm32h723xx_1D0028-if00 at 23:01:37 rtsp://cam/x Kalico v2026.11.00-0");
ok(!/fe80|b8:27|usb-Klipper|rtsp/.test(sc2) && sc2.includes("23:01:37") && sc2.includes("v2026.11.00-0"), "scrubStr addresses " + sc2);
ok(panel.secretHits("password: hunter2hunter").length === 1, "secret hit");
ok(panel.secretHits("123456789:AAHdqTcvCH1vGWJxfSeofSAs0K5PALDsawq").length >= 1, "telegram token");
ok(panel.secretHits("speed 100 mm/s, H1 -50 %").length === 0, "no false secret");

// ------------------------------------------------------------ fakes
class KV {
  constructor() { this.m = new Map(); this.writes = 0; }
  async get(k, o) { const e = this.m.get(k); if (!e) return null; return (o === "arrayBuffer" || (o && o.type === "arrayBuffer")) ? e.v : typeof e.v === "string" ? e.v : new TextDecoder().decode(e.v); }
  async getWithMetadata(k, o) { const e = this.m.get(k); if (!e) return { value: null, metadata: null }; return { value: e.v, metadata: e.meta || null }; }
  async put(k, v, o = {}) { this.writes++; const meta = o.metadata ? JSON.parse(JSON.stringify(o.metadata)) : null; if (meta && JSON.stringify(meta).length > 1024) throw new Error("metadata too big"); this.m.set(k, { v: typeof v === "string" ? v : v.slice(0), meta, ttl: o.expirationTtl }); }
  async delete(k) { this.m.delete(k); }
  async list({ prefix, limit, cursor }) {
    this.lists = (this.lists || 0) + 1;
    if (limit === undefined) {      // the daily count: two keys a page
      const all = [...this.m.keys()].filter(k => k.startsWith(prefix)).sort(), at = Number(cursor || 0);
      return { keys: all.slice(at, at + 2).map(k => ({ name: k, metadata: this.m.get(k).meta })), list_complete: at + 2 >= all.length, cursor: String(at + 2) };
    }
    return { keys: [...this.m.keys()].filter(k => k.startsWith(prefix)).sort().slice(0, limit).map(k => ({ name: k, metadata: this.m.get(k).meta })) }; }
}
const gh = [];
let ghFail = false, ghList = [];
const ghGone = new Set();       // issues deleted by hand on GitHub
globalThis.fetch = async (url, init) => {
  const body = init.body ? JSON.parse(init.body) : null;
  gh.push({ url: String(url), method: init.method, body, auth: init.headers.Authorization });
  if (ghFail) return new Response(JSON.stringify({ message: "Bad credentials" }), { status: 401 });
  if (init.method === "GET" && /\/issues\?state=all/.test(url)) return new Response(JSON.stringify(/page=1$/.test(url) ? ghList : []), { status: 200 });
  const id = /\/issues\/(\d+)(\/comments)?$/.exec(String(url));
  if (id && ghGone.has(Number(id[1]))) return new Response(JSON.stringify({ message: "This issue was deleted" }), { status: ghGone.status || 410 });
  const num = gh.length + 100;
  return new Response(JSON.stringify({ number: num, html_url: "https://github.com/x/y/issues/" + num }), { status: 201 });
};
const env = { REPORTS: new KV(), HMAC_SECRET: "s".repeat(40), ADMIN_TOKEN: "admin-token-xyz", GITHUB_TOKEN: "ghp_fake",
  PRIVATE_REPO: "me/pc-reports", PUBLIC_REPO: "me/klipper-phase-correction" };
const BASE = "https://pc-reports.example.workers.dev";
const call = (p, init) => worker.fetch(new Request(BASE + p, init), env, {});

function bundle(extra = []) {
  const files = [{ name: "verify-20261206-223143.json", data: enc8('{"type":"verify"}') },
    { name: "verify-20261206-223143.png", data: new Uint8Array(crypto.randomBytes(3000)) }, ...extra];
  const manifest = { type: "phase_correction-report", schema: 1, files: files.map(f => ({ name: f.name, bytes: f.data.length, sha256: panel.sha256hex(f.data) })) };
  return panel.zipStore([...files, { name: "manifest.json", data: enc8(JSON.stringify(manifest)) }]);
}
async function send(meta, zip = bundle(), reuse) {
  const ch = reuse || await (await call("/v1/challenge")).json();
  const nonce = await proofOfWork(ch.challenge, ch.bits);
  const fd = new FormData();
  fd.append("challenge", ch.challenge); fd.append("nonce", String(nonce));
  fd.append("meta", JSON.stringify(meta)); fd.append("bundle", zip, "report.zip");
  const res = await postForm(fd);
  return { res, j: await res.json(), ch };
}
async function postForm(fd) {
  const r = new Response(fd), body = await r.arrayBuffer();
  return call("/v1/report", { method: "POST", body, headers: { "Content-Type": r.headers.get("content-type"), "Content-Length": String(body.byteLength) } });
}

// ------------------------------------------------------------ private report
const t0 = Date.now();
const p1 = await send({ dest: "private", kind: "problem", printer: "Voron 2.4 350\nsecond line", title: "Y louder after calibration",
  detected: "Kalico v2026 · corexy · stepper_x TMC2240", plugin: "0.13.1", summary: ["Verification 2026-12-06 X -50 %"],
  comment: "belts new ``` @tetsu97 [x](http://evil)", contact: "me@example.com" });
console.log("proof of work + send:", Date.now() - t0, "ms");
ok(p1.res.status === 200 && /^PC-[A-Z2-9]{4}-[A-Z2-9]{4}$/.test(p1.j.code), "private accepted " + JSON.stringify(p1.j));
const iss = gh.find(c => c.url.endsWith("/repos/me/pc-reports/issues"));
ok(iss && iss.body.labels[0] === "private" && iss.body.body.includes("me@example.com"), "private issue with contact");
ok(iss && /^PC-[A-Z2-9]{4}-[A-Z2-9]{4} \[problem\] Voron 2\.4 350 second line: Y louder after calibration$/.test(iss.body.title), "private title: " + (iss && iss.body.title));
ok(iss && iss.body.body.includes("**Problem or bug**") && iss.body.body.includes("Kalico v2026 · corexy"), "kind and detected in the body");
ok(iss && /````text\nbelts new ``` @tetsu97/.test(iss.body.body), "comment fenced");
const link = /\(([^)]*\/v1\/file\/[^)]*)\)/.exec(iss.body.body)[1];
ok((await call(link.slice(BASE.length))).status === 200, "signed download works");
ok((await call(`/v1/file/${p1.j.code}`)).status === 403, "unsigned download refused");
ok((await call(`/v1/file/${p1.j.code}?k=${"0".repeat(32)}`)).status === 403, "bad signature refused");
const pub1 = await call(`/v1/publish/${p1.j.code}`, { method: "POST", headers: { Authorization: "Bearer admin-token-xyz" } });
ok(pub1.status === 409, "private report cannot be published");
ok(!env.REPORTS.m.has("meta:" + p1.j.code), "no meta kept for private");

// replay of a used challenge
const rep = await send({ dest: "private" }, bundle(), p1.ch);
ok(rep.res.status === 400 && /used/.test(rep.j.error), "challenge reuse refused " + JSON.stringify(rep.j));
// wrong nonce
{
  const ch = await (await call("/v1/challenge")).json();
  const fd = new FormData();
  fd.append("challenge", ch.challenge); fd.append("nonce", "1"); fd.append("meta", '{"dest":"private"}'); fd.append("bundle", bundle(), "r.zip");
  const r = await postForm(fd);
  ok(r.status === 400, "bad proof of work refused (or nonce 1 happened to work)");
}
// forged challenge
{
  const fd = new FormData();
  fd.append("challenge", `${Math.floor(Date.now() / 1000)}.0123456789abcdef.${"a".repeat(32)}`); fd.append("nonce", "1");
  fd.append("meta", '{"dest":"private"}'); fd.append("bundle", bundle(), "r.zip");
  ok((await postForm(fd)).status === 400, "forged challenge refused");
  ok((await call("/v1/report", { method: "POST", body: fd })).status === 411, "no Content-Length refused");
}
// bad ZIPs
{
  const bad = await send({ dest: "private" }, new Blob([enc8("not a zip at all, sorry")]));
  ok(bad.res.status === 400, "garbage refused");
  const trav = await send({ dest: "private" }, bundle([{ name: "../etc/passwd", data: enc8("x") }]));
  ok(trav.res.status === 400 && /bad file name/.test(trav.j.error), "path traversal refused");
  const nom = panel.zipStore([{ name: "a.json", data: enc8("{}") }]);
  ok((await send({ dest: "private" }, nom)).res.status === 400, "no manifest refused");
  const z = new Uint8Array(await bundle().arrayBuffer());
  z[8] = 8;   // first local header says deflate; the central one still stored
  const dv = new DataView(z.buffer);
  for (let i = z.length - 22; i > 0; i--) if (dv.getUint32(i, true) === 0x02014b50) { z[i + 10] = 8; break; }
  ok((await send({ dest: "private" }, new Blob([z]))).res.status === 400, "compressed entry refused");
  ok((await send({ dest: "nobody" })).res.status === 400, "bad destination refused");
  const exe = await send({ dest: "private" }, bundle([{ name: "run.exe", data: enc8("MZ") }]));
  ok(exe.res.status === 400 && /bad file name/.test(exe.j.error), "unknown file type refused");
  const extra = new Uint8Array(await bundle().arrayBuffer());
  const files = [{ name: "a.json", data: enc8("{}") }, { name: "b.txt", data: enc8("hidden") }];
  const lie = panel.zipStore([...files, { name: "manifest.json", data: enc8(JSON.stringify({ type: "phase_correction-report", files: [{ name: "a.json", bytes: 2 }] })) }]);
  const lj = await send({ dest: "private" }, lie);
  ok(lj.res.status === 400 && /does not match/.test(lj.j.error), "file missing from the manifest refused " + JSON.stringify(lj.j) + extra.length);
  const writes0 = env.REPORTS.writes;
  await send({ dest: "private" }, new Blob([enc8("garbage again")]));
  ok(env.REPORTS.writes === writes0, "a refused report costs no KV write");
}
// delete
ok((await call(`/v1/report/${p1.j.code}/delete`, { method: "POST", body: JSON.stringify({ token: "nope" }) })).status === 403, "wrong delete token");
const del = await call(`/v1/report/${p1.j.code}/delete`, { method: "POST", body: JSON.stringify({ token: p1.j.delete_token }) });
ok(del.status === 200 && !env.REPORTS.m.has("zip:" + p1.j.code), "deleted");
const blank = gh.find(c => c.method === "PATCH" && /\/repos\/me\/pc-reports\/issues\/\d+$/.test(c.url));
ok(blank && blank.body.state === "closed" && /\[deleted\]$/.test(blank.body.title) && !blank.body.body.includes("me@example.com") && !blank.body.title.includes("Voron"), "private issue blanked on delete " + JSON.stringify(blank && blank.body));
ok((await call(link.slice(BASE.length))).status === 404, "deleted report gone");

// ------------------------------------------------------------ public report
gh.length = 0;
const p2 = await send({ dest: "public", printer: "Sovol SV08", plugin: "0.13.1", summary: ["Verification X -60 %"], comment: "Voron 2.4", contact: "discord: secret_me" });
ok(p2.res.status === 200, "public accepted");
const iss2 = gh.find(c => c.url.endsWith("/repos/me/pc-reports/issues"));
ok(iss2 && iss2.body.labels[0] === "wants-public", "queued privately with wants-public");
ok((await call(`/v1/publish/${p2.j.code}`, { method: "POST" })).status === 403, "publish needs admin token");
ok((await call(`/v1/publish/${p2.j.code}`, { method: "POST", headers: { Authorization: "Bearer wrong" } })).status === 403, "publish wrong token");
const pub = await call(`/v1/publish/${p2.j.code}`, { method: "POST", headers: { Authorization: "Bearer admin-token-xyz" } });
const pubj = await pub.json();
const pi = gh.find(c => c.url.endsWith("/repos/me/klipper-phase-correction/issues"));
ok(pub.status === 200 && pi && !pi.body.body.includes("secret_me") && pi.body.body.includes("Voron 2.4"), "published without contact " + JSON.stringify(pubj));
ok(pi && pi.body.title === "[test] Sovol SV08: Verification X -60 %", "public title: " + (pi && pi.body.title));
ok(!env.REPORTS.m.get("meta:" + p2.j.code).v.includes("secret_me"), "contact not kept for publishing");
ok(gh.some(c => c.url.endsWith("/repos/me/pc-reports/issues") && /^PC-\S+ \[test\] \[wants public\] Sovol SV08: /.test(c.body.title)), "queued title");
ok((await call(`/v1/file/${p2.j.code}`)).status === 200, "public download without signature");
const again = await call(`/v1/publish/${p2.j.code}`, { method: "POST", headers: { Authorization: "Bearer admin-token-xyz" } });
ok(again.status === 200 && gh.filter(c => c.url.endsWith("/repos/me/klipper-phase-correction/issues")).length === 1, "publish is idempotent");
const del2 = await call(`/v1/report/${p2.j.code}/delete`, { method: "POST", body: JSON.stringify({ token: p2.j.delete_token }) });
ok(del2.status === 200 && gh.some(c => c.method === "PATCH" && c.url.includes("/klipper-phase-correction/issues/") && c.body.state === "closed" && /^\[deleted\]/.test(c.body.title)), "reporter can delete the public issue");

// plugin version is the only field outside a code block: anything else is dropped
gh.length = 0;
const p4 = await send({ dest: "private", plugin: "0.13\n@tetsu97 ![x](http://evil/p.png)", summary: ["x"] });
const iss4 = gh.find(c => c.url.endsWith("/repos/me/pc-reports/issues"));
ok(p4.res.status === 200 && iss4 && !iss4.body.body.includes("@tetsu97") && !iss4.body.body.includes("evil"), "plugin field cannot inject");

// daily purge: private issues older than 90 days lose their details
gh.length = 0;
const old = new Date(Date.now() - 91 * 86400e3).toISOString();
ghList = [
  { number: 9, created_at: old, pull_request: { url: "x" }, body: "a pull request" },
  { number: 1, created_at: old, body: "Report **PC-AAAA-BBBB** ... me@example.com\n<!-- pc-report:PC-AAAA-BBBB -->" },
  { number: 2, created_at: old, body: "Report **PC-CCCC-DDDD**: expired\n\n<!-- pc-purged -->" },
  { number: 3, created_at: new Date().toISOString(), body: "<!-- pc-report:PC-EEEE-FFFF -->" },
];
let job;
await worker.scheduled({}, env, { waitUntil: pr => { job = pr; } });
await job;
const purged = gh.filter(c => c.method === "PATCH");
ok(purged.length === 1 && purged[0].url.endsWith("/issues/1") && /\[expired\]$/.test(purged[0].body.title) && !purged[0].body.body.includes("me@example.com"), "old private issue purged past a pull request " + JSON.stringify(purged.map(c => c.url)));

// a delete during a publish: the publish undoes its public issue
gh.length = 0;
const p5 = await send({ dest: "public", printer: "Race", summary: ["x"] });
env.REPORTS.m.set("gone:" + p5.j.code, { v: "1" });       // as a delete would, mid-publish
const pub5 = await call(`/v1/publish/${p5.j.code}`, { method: "POST", headers: { Authorization: "Bearer admin-token-xyz" } });
ok(pub5.status === 404 && !gh.some(c => c.url.endsWith("/repos/me/klipper-phase-correction/issues")), "no publish after a delete");
env.REPORTS.m.delete("gone:" + p5.j.code);
const realGet = env.REPORTS.get.bind(env.REPORTS);
let gets = 0;
env.REPORTS.get = async (k, o) => (k === "gone:" + p5.j.code && ++gets === 2) ? "1" : realGet(k, o);
const pub6 = await call(`/v1/publish/${p5.j.code}`, { method: "POST", headers: { Authorization: "Bearer admin-token-xyz" } });
env.REPORTS.get = realGet;
ok(pub6.status === 409 && !env.REPORTS.m.has("zip:" + p5.j.code) && gh.some(c => c.method === "PATCH" && c.url.includes("/klipper-phase-correction/issues/") && /^\[deleted\]/.test(c.body.title)), "publish undone when deleted meanwhile");

// GitHub down: the reporter is told and nothing is kept
ghFail = true;
const keys0 = env.REPORTS.m.size;
const p3 = await send({ dest: "private", summary: ["x"] });
ok(p3.res.status === 502 && !p3.j.code && [...env.REPORTS.m.keys()].filter(k => k.startsWith("zip:")).length === [...env.REPORTS.m.keys()].filter(k => k.startsWith("zip:")).length && env.REPORTS.m.size <= keys0 + 1, "not stored when GitHub fails " + JSON.stringify(p3.j));
ghFail = false;
const use = JSON.parse(env.REPORTS.m.get("usage").v);
ok(Object.values(use.days)[0].n === 4 && Object.values(use.days)[0].bytes > 0, "usage counted " + JSON.stringify(use));

// ------------------------------------------------------------ abuse and failures
const admin = { method: "POST", headers: { Authorization: "Bearer admin-token-xyz" } };
const drop = r => call(`/v1/report/${r.code}/delete`, { method: "POST", body: JSON.stringify({ token: r.delete_token }) });
const publicIssues = () => gh.filter(c => c.method === "POST" && c.url.endsWith("/repos/me/klipper-phase-correction/issues")).length;
const emptied = () => gh.filter(c => c.method === "PATCH" && c.url.includes("/klipper-phase-correction/issues/") && /^\[deleted\]/.test(c.body.title)).length;
// no request lists the KV (1000 list calls a day on the free plan)
env.REPORTS.lists = 0;
{
  const r = (await send({ dest: "public", summary: ["x"] })).j;
  await call("/v1/file/PC-AAAA-AAAA"); await call(`/v1/file/${r.code}`);
  ok((await call(`/v1/publish/${r.code}`, admin)).status === 200, "published without list()");
  // the public issue was deleted by hand on GitHub: the reporter can still delete
  ghGone.add(env.REPORTS.m.get("zip:" + r.code).meta.public_issue);
  const stored = JSON.parse(env.REPORTS.m.get("usage").v).stored;
  const bytes = env.REPORTS.m.get("zip:" + r.code).meta.bytes;
  ok((await drop(r)).status === 200 && !env.REPORTS.m.has("zip:" + r.code), "deletable when its issue is gone (410)");
  ok(JSON.parse(env.REPORTS.m.get("usage").v).stored === stored - bytes, "a deleted report frees its space");
  ok(env.REPORTS.lists === 0, "requests use no list(): " + env.REPORTS.lists);
}
{ // 404 from GitHub (a token without access) is a failure, not "gone"
  const r = (await send({ dest: "private", summary: ["x"] })).j;
  ghGone.add(env.REPORTS.m.get("zip:" + r.code).meta.issue); ghGone.status = 404;
  ok((await drop(r)).status === 502 && env.REPORTS.m.has("zip:" + r.code), "a 404 from GitHub keeps the report");
  ghGone.clear(); ghGone.status = 0;
  ok((await drop(r)).status === 200, "and it can be deleted later");
}
{ // storage fails after the public issue was created: the issue is emptied, a retry works
  const r = (await send({ dest: "public", summary: ["x"] })).j;
  const real = env.REPORTS.getWithMetadata.bind(env.REPORTS);
  gh.length = 0;
  env.REPORTS.getWithMetadata = async (k, o) => { if (o && o.type === "stream") throw new Error("KV down"); return real(k, o); };
  const bad = await call(`/v1/publish/${r.code}`, admin);
  env.REPORTS.getWithMetadata = real;
  ok(bad.status === 503 && publicIssues() === 1 && emptied() === 1, "public issue emptied when storage fails " + bad.status);
  ok((await call(`/v1/publish/${r.code}`, admin)).status === 200, "publish can be repeated");
  await drop(r);
}
{ // one proof of work, parallel posts while KV does not show the write yet
  const ch = await (await call("/v1/challenge")).json(), get = env.REPORTS.get.bind(env.REPORTS);
  env.REPORTS.get = async (k, o) => k.startsWith("pow:") ? null : get(k, o);
  const rs = await Promise.all(Array.from({ length: 8 }, () => send({ dest: "private", summary: ["x"] }, bundle(), ch)));
  env.REPORTS.get = get;
  ok(rs.filter(r => r.res.status === 200).length === 1, "one report per proof of work");
  const seen = new Set();       // another instance of the Worker: the ONCE limit
  env.ONCE = { limit: async ({ key }) => ({ success: !seen.has(key) && !!seen.add(key) }) };
  const c2 = await (await call("/v1/challenge")).json(); seen.add(c2.challenge.split(".")[1]);
  ok((await send({ dest: "private" }, bundle(), c2)).res.status === 400, "used challenge refused by the ONCE limit");
  delete env.ONCE;
}
{ // the limits see one client per IPv6 /64, and apply to reads too
  const keys = [];
  env.READ_LIMITER = { limit: async ({ key }) => { keys.push(key); return { success: keys.length < 5 }; } };
  const from = ip => call("/v1/challenge", { headers: { "CF-Connecting-IP": ip } });
  for (const ip of ["2001:db8:0:12::1", "2001:0db8::12:aaaa:bbbb:cccc:dddd", "2001:DB8:0:13::1", "203.0.113.7"]) await from(ip);
  ok(keys[0] === "2001:db8:0:12::/64" && keys[1] === keys[0] && keys[2] === "2001:db8:0:13::/64" && keys[3] === "203.0.113.7", "client keys " + keys);
  ok((await from("203.0.113.7")).status === 429, "reads are limited");
  ok((await call("/v1/publish/PC-AAAA-AAAA", admin)).status === 404, "publishing is not");
  delete env.READ_LIMITER;
}
{ // one sender cannot use up the day's 150 MB
  const big = bundle([{ name: "klippy.log", data: new Uint8Array(14e6) }]), say = console.log;
  const post = async ip => {
    const ch = await (await call("/v1/challenge")).json(), fd = new FormData();
    fd.append("challenge", ch.challenge); fd.append("nonce", String(await proofOfWork(ch.challenge, ch.bits)));
    fd.append("meta", '{"dest":"private","summary":["x"]}'); fd.append("bundle", big, "r.zip");
    const r = new Response(fd), body = await r.arrayBuffer();
    return (await call("/v1/report", { method: "POST", body, headers: { "CF-Connecting-IP": ip, "Content-Type": r.headers.get("content-type"), "Content-Length": String(body.byteLength) } })).status;
  };
  const st = []; for (let i = 0; i < 5; i++) st.push(await post("198.51.100.1"));
  ok(st.join() === "200,200,200,429,429", "share per sender " + st);
  ok(await post("198.51.100.2") === 200, "others can still send");
  ok(![...env.REPORTS.m].some(([k, e]) => /198\.51|203\.0/.test(k + JSON.stringify(e.meta) + (typeof e.v === "string" ? e.v : ""))), "no address stored");
  console.log = say;
}
{ // the daily job counts what is really stored
  const u = JSON.parse(env.REPORTS.m.get("usage").v); u.stored = 790e6; env.REPORTS.m.get("usage").v = JSON.stringify(u);
  let p; await worker.scheduled({}, env, { waitUntil: x => { p = x; } }); await p;
  const real = [...env.REPORTS.m].filter(([k]) => k.startsWith("zip:")).reduce((a, [, e]) => a + e.meta.bytes, 0);
  ok(JSON.parse(env.REPORTS.m.get("usage").v).stored === real && real > 50e6, "stored bytes counted again " + real);
  // a record from before "stored": the sum of the days, as it was
  env.REPORTS.m.set("usage", { v: JSON.stringify({ days: { [new Date().toISOString().slice(0, 10)]: { n: 1, bytes: 1000 } } }) });
  await send({ dest: "private", summary: ["x"] });
  ok(JSON.parse(env.REPORTS.m.get("usage").v).stored > 1000, "old usage record taken over");
}
// CORS
const opt = await call("/v1/report", { method: "OPTIONS" });
ok(opt.status === 204 && opt.headers.get("Access-Control-Allow-Origin") === "*", "CORS preflight");
// KV writes per private report: pow + zip + usage
console.log("KV writes:", env.REPORTS.writes);
console.log(fails ? `${fails} of ${n} FAILED` : `all ${n} ok`);
process.exit(fails ? 1 : 0);
