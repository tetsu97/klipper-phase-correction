// phase_correction report relay: a Cloudflare Worker that receives the ZIP a
// user builds and sends from the web panel (Past tests -> Report), keeps it
// in Workers KV for 90 days and opens an issue in the developer's PRIVATE
// repository. A report the user marked "public" is published as an issue in
// the public repository only after the developer adds the `publish` label
// (see publish.yml). Nobody needs an account to send a report.
//
// What it never keeps: IP addresses (used only by the rate limiters and, in
// the Worker's memory, the daily share per sender; never stored), cookies, anything outside the ZIP and the short form fields.
// After 90 days the ZIP expires and a daily cron job blanks the private
// issue (printer, comment, contact); the reporter can delete earlier.
//
// Bindings (wrangler.toml): REPORTS (KV); optional rate limits: LIMITER
// (reports), READ_LIMITER (everything else), ONCE (one use per challenge).
// KV's free plan allows 100000 reads but only 1000 writes, deletes and
// list() calls a day: no request may cause a list() (the daily cron does one).
// Secrets: GITHUB_TOKEN (fine-grained, Issues read/write on both
// repositories), HMAC_SECRET (random, 32+ bytes), ADMIN_TOKEN (random).
// Vars: PRIVATE_REPO ("owner/name"), PUBLIC_REPO ("owner/name").

const VERSION = 1;
const MAX_ZIP = 20e6;            // bytes; the panel stops at the same size
const MAX_STORED = 800e6;        // bytes kept in KV at most (free plan: 1 GB)
const MAX_DAY_BYTES = 150e6;     // bytes accepted a day
const MAX_FILES = 64;
const MAX_TEXT = 4000;           // comment
const MAX_CONTACT = 120;
const MAX_SUMMARY = 20;          // lines
const TTL = 90 * 86400;          // seconds a report is kept
const POW_BITS = 18;             // about 260k hashes: 1-3 s in the panel
const CHALLENGE_AGE = 600;       // seconds
const DAILY_CAP = 200;           // reports per day for the whole service
const CLIENT_DAY_BYTES = 45e6;   // of these, per sender (in memory, see share())
const NAME_RX = /^[A-Za-z0-9][A-Za-z0-9._-]{0,114}\.(json|png|txt|log)$/;
const PLUGIN_RX = /^[\w.+-]{1,40}$/;
const PURGED = "<!-- pc-purged -->";
const CODE_RX = /^PC-[A-Z2-9]{4}-[A-Z2-9]{4}$/;

const CORS = {
  "Access-Control-Allow-Origin": "*",
  "Access-Control-Allow-Methods": "GET, POST, OPTIONS",
  "Access-Control-Allow-Headers": "Content-Type",
  "Access-Control-Max-Age": "86400",
};

function json(obj, status = 200) {
  return new Response(JSON.stringify(obj), {
    status, headers: { "Content-Type": "application/json", ...CORS } });
}
const fail = (status, error) => json({ error }, status);
const enc = new TextEncoder();

function hex(buf) {
  return [...new Uint8Array(buf)].map(b => b.toString(16).padStart(2, "0")).join("");
}
async function sha256(text) {
  return hex(await crypto.subtle.digest("SHA-256", enc.encode(text)));
}
async function hmac(secret, text) {
  const key = await crypto.subtle.importKey("raw", enc.encode(secret),
    { name: "HMAC", hash: "SHA-256" }, false, ["sign"]);
  return hex(await crypto.subtle.sign("HMAC", key, enc.encode(text)));
}
function same(a, b) {
  if (typeof a !== "string" || typeof b !== "string" || a.length !== b.length) return false;
  let d = 0;
  for (let i = 0; i < a.length; i++) d |= a.charCodeAt(i) ^ b.charCodeAt(i);
  return d === 0;
}
function randomCode() {
  const abc = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789", b = crypto.getRandomValues(new Uint8Array(8));
  const s = [...b].map(x => abc[x % abc.length]).join("");
  return `PC-${s.slice(0, 4)}-${s.slice(4)}`;
}
function randomToken() { return hex(crypto.getRandomValues(new Uint8Array(24))); }

// The key of the rate limits: the IPv4 address, or the /64 of an IPv6 one (a
// single connection usually has the whole /64).
function clientKey(req) {
  const ip = (req.headers.get("CF-Connecting-IP") || "?").toLowerCase();
  if (!ip.includes(":")) return ip;
  const [head, tail] = ip.split("::"), h = head ? head.split(":") : [];
  if (tail !== undefined) { const t = tail ? tail.split(":") : []; while (h.length + t.length < 8) h.push("0"); h.push(...t); }
  return h.slice(0, 4).map(x => x.replace(/^0+(?=.)/, "")).join(":") + "::/64";
}
async function limited(limiter, key) { return !!limiter && !(await limiter.limit({ key })).success; }
// Bytes a sender had accepted today. Only in this Worker instance's memory:
// nothing about the sender is stored, so it is a brake (an instance lives
// minutes to hours), not an exact limit.
const senders = { day: "", bytes: new Map() };
function share(key, today, add = 0) {
  if (senders.day !== today || senders.bytes.size > 5000) { senders.day = today; senders.bytes.clear(); }
  const n = (senders.bytes.get(key) || 0) + add;
  if (add) senders.bytes.set(key, n);
  return n;
}

// --------------------------------------------------------------- proof of work
const usedChallenges = new Set();
async function challenge(env, now) {
  const t = Math.floor(now / 1000), r = randomToken().slice(0, 16);
  const c = `${t}.${r}`;
  return { challenge: `${c}.${(await hmac(env.HMAC_SECRET, "pow:" + c)).slice(0, 32)}`, bits: POW_BITS };
}
async function checkWork(env, now, ch, nonce) {
  const m = /^(\d{9,12})\.([0-9a-f]{16})\.([0-9a-f]{32})$/.exec(ch || "");
  if (!m || !/^\d{1,12}$/.test(nonce || "")) return "bad challenge";
  if (!same((await hmac(env.HMAC_SECRET, `pow:${m[1]}.${m[2]}`)).slice(0, 32), m[3])) return "bad challenge";
  const age = now / 1000 - Number(m[1]);
  if (age < -60 || age > CHALLENGE_AGE) return "challenge expired, try again";
  const h = await sha256(`${ch}:${nonce}`);
  if (parseInt(h.slice(0, 8), 16) >= 2 ** (32 - POW_BITS)) return "bad proof of work";
  // KV shows a write late: of parallel requests with one challenge, this
  // instance's memory and the ONCE limit catch most (not all: Cloudflare
  // spreads them over instances; 2 of 3 passed in a live test), KV the later
  // ones.  The limits per client and per day still count each of them.
  if (usedChallenges.has(m[2])) return "challenge already used";
  if (usedChallenges.size > 5000) usedChallenges.clear();
  usedChallenges.add(m[2]);
  if (await limited(env.ONCE, m[2]) || await env.REPORTS.get("pow:" + m[2])) return "challenge already used";
  await env.REPORTS.put("pow:" + m[2], "1", { expirationTtl: CHALLENGE_AGE + 120 });
  return null;
}

// --------------------------------------------------------------- ZIP check
// The panel writes stored (uncompressed) entries with plain names. Anything
// else is refused: no folders, no compression, no duplicates.
function readZip(buf) {
  const u = new Uint8Array(buf), dv = new DataView(buf);
  if (u.length < 22) throw new Error("not a ZIP");
  let e = -1;
  for (let i = u.length - 22; i >= Math.max(0, u.length - 22 - 65535); i--)
    if (dv.getUint32(i, true) === 0x06054b50) { e = i; break; }
  if (e < 0) throw new Error("not a ZIP");
  const count = dv.getUint16(e + 10, true), cenSize = dv.getUint32(e + 12, true), cenOff = dv.getUint32(e + 16, true);
  if (count > MAX_FILES) throw new Error("too many files");
  if (cenOff + cenSize > e) throw new Error("broken ZIP");
  const files = new Map(), spans = [], dec = new TextDecoder("utf-8", { fatal: true });
  let p = cenOff;
  for (let k = 0; k < count; k++) {
    if (p + 46 > e || dv.getUint32(p, true) !== 0x02014b50) throw new Error("broken ZIP");
    const method = dv.getUint16(p + 10, true), csize = dv.getUint32(p + 20, true), size = dv.getUint32(p + 24, true);
    const nlen = dv.getUint16(p + 28, true), xlen = dv.getUint16(p + 30, true), clen = dv.getUint16(p + 32, true);
    const off = dv.getUint32(p + 42, true);
    const name = dec.decode(u.subarray(p + 46, p + 46 + nlen));
    if (method !== 0 || csize !== size) throw new Error("compressed entries are not accepted");
    if (!NAME_RX.test(name) || files.has(name)) throw new Error("bad file name in the ZIP: " + name.slice(0, 40));
    if (off + 30 > cenOff || dv.getUint32(off, true) !== 0x04034b50) throw new Error("broken ZIP");
    const lnlen = dv.getUint16(off + 26, true);
    if (dv.getUint16(off + 8, true) !== 0 || lnlen !== nlen || dv.getUint32(off + 18, true) !== size
      || dec.decode(u.subarray(off + 30, off + 30 + lnlen)) !== name) throw new Error("broken ZIP");
    const start = off + 30 + lnlen + dv.getUint16(off + 28, true);
    if (start + size > cenOff) throw new Error("broken ZIP");
    spans.push([off, start + size]);
    files.set(name, u.subarray(start, start + size));
    p += 46 + nlen + xlen + clen;
  }
  spans.sort((a, b) => a[0] - b[0]);
  for (let k = 1; k < spans.length; k++) if (spans[k][0] < spans[k - 1][1]) throw new Error("broken ZIP");
  if (!files.has("manifest.json")) throw new Error("no manifest.json");
  let manifest;
  try { manifest = JSON.parse(dec.decode(files.get("manifest.json"))); } catch (err) { throw new Error("manifest.json is not JSON"); }
  if (!manifest || manifest.type !== "phase_correction-report") throw new Error("not a phase_correction report");
  const listed = Array.isArray(manifest.files) ? manifest.files.map(f => f && f.name) : [];
  const inZip = [...files.keys()].filter(n => n !== "manifest.json");
  if (listed.length !== inZip.length || !inZip.every(n => listed.includes(n) && files.get(n).length === manifest.files.find(f => f.name === n).bytes))
    throw new Error("manifest.json does not match the files");
  return { files, manifest };
}

// --------------------------------------------------------------- form fields
function str(x, max) { return typeof x === "string" ? x.replace(/\r/g, "").slice(0, max) : ""; }
function readMeta(text) {
  let m;
  try { m = JSON.parse(text || ""); } catch (err) { return null; }
  if (!m || typeof m !== "object") return null;
  const dest = m.dest === "public" ? "public" : m.dest === "private" ? "private" : null;
  if (!dest) return null;
  const kind = ["result", "problem", "question"].includes(m.kind) ? m.kind : "result";
  const line = (x, max) => str(x, max).replace(/\n/g, " ").trim();
  return { dest, kind, plugin: PLUGIN_RX.test(m.plugin || "") ? m.plugin : "", comment: str(m.comment, MAX_TEXT),
    printer: line(m.printer, 80), title: line(m.title, 120), detected: line(m.detected, 400),
    contact: str(m.contact, MAX_CONTACT).replace(/\n/g, " "),
    summary: (Array.isArray(m.summary) ? m.summary : []).slice(0, MAX_SUMMARY).map(s => str(s, 300).replace(/\n/g, " ")) };
}

// --------------------------------------------------------------- GitHub
// user text goes into a code block (no markdown, no @mentions, no links)
function block(text) {
  const runs = (text.match(/`+/g) || []).map(s => s.length);
  const fence = "`".repeat(Math.max(3, ...runs.map(n => n + 1)));
  return `${fence}text\n${text}\n${fence}`;
}
async function github(env, method, path, body) {
  const res = await fetch("https://api.github.com" + path, {
    method,
    headers: { Authorization: `Bearer ${env.GITHUB_TOKEN}`, Accept: "application/vnd.github+json",
      "X-GitHub-Api-Version": "2022-11-28", "User-Agent": "phase-correction-relay",
      "Content-Type": "application/json" },
    body: body ? JSON.stringify(body) : undefined,
  });
  const j = await res.json().catch(() => ({}));
  if (!res.ok) throw Object.assign(new Error(`GitHub ${res.status}: ${j.message || ""}`.trim()), { status: res.status });
  return j;
}
// For clean-up: an issue deleted by hand (410) needs none. Not for a 404: that
// is also the answer to a token without access, and the issue still exists.
async function unlessGone(promise) {
  try { return await promise; } catch (err) { if (err.status !== 410) throw err; return null; }
}
const KIND_NAME = { result: "Test result", problem: "Problem or bug", question: "Question or idea" };
const KIND_TAG = { result: "test", problem: "problem", question: "question" };
// issue title: user text, one line; GitHub does not render markdown in titles
function issueTitle(meta, fallback) {
  const what = meta.title || meta.summary[0] || fallback;
  return `${meta.printer ? meta.printer + ": " : ""}${what}`.slice(0, 150);
}
function issueText(code, meta, zip, link, forPublic) {
  const files = [...zip.files.entries()].map(([n, d]) => `| \`${n}\` | ${d.length} |`).join("\n");
  const lines = [
    `Report **${code}** sent from the web panel (phase_correction ${meta.plugin || "?"}).`,
    forPublic ? "" : `Wanted: **${meta.dest === "public" ? "public (add the `publish` label to publish it)" : "private, developer only"}**`,
    "",
    `**${KIND_NAME[meta.kind]}**`,
    "",
    "### Printer",
    block(meta.printer || "(not given)"),
    meta.detected ? "Found on the printer:\n" + block(meta.detected) : "",
    "",
    "### Tests",
    meta.summary.length ? block(meta.summary.join("\n")) : "_none picked_",
    "",
    "### Comment",
    meta.comment.trim() ? block(meta.comment.trim()) : "_none_",
  ];
  if (!forPublic) lines.push("", "### Contact", meta.contact.trim() ? block(meta.contact.trim()) : "_none_");
  lines.push("", `### Files ([download the ZIP](${link}))`, "| file | bytes |", "|---|---|", files);
  if (!forPublic) lines.push("", `<!-- pc-report:${code} -->`, `_Kept until ${new Date(Date.now() + TTL * 1000).toISOString().slice(0, 10)} unless the reporter deletes it._`);
  return lines.join("\n");
}

// --------------------------------------------------------------- usage
// {days: {"2026-12-06": {n, bytes}}, stored}: what was accepted on each of the
// last 90 days, and the bytes in KV now (counted again daily: recount). KV is
// eventually consistent, so the limits are approximate, which is fine for them
async function usage(env, now) {
  const u = JSON.parse(await env.REPORTS.get("usage") || "null") || { days: {} };
  const keep = new Date(now - TTL * 1000).toISOString().slice(0, 10);
  for (const d of Object.keys(u.days)) if (d < keep) delete u.days[d];
  const today = new Date(now).toISOString().slice(0, 10);
  const day = u.days[today] || { n: 0, bytes: 0 };
  const stored = typeof u.stored === "number" ? u.stored : Object.values(u.days).reduce((a, d) => a + d.bytes, 0);
  return { u, today, day, stored };
}
async function addStored(env, now, bytes) {
  try {
    const { u, stored } = await usage(env, now);
    u.stored = Math.max(0, stored + bytes);
    await env.REPORTS.put("usage", JSON.stringify(u));
  } catch (err) { console.log("usage not counted", err.message); }
}
// daily: what is really stored (reports expire, are deleted, stay published)
async function recount(env, now) {
  let stored = 0, cursor;
  do {
    const page = await env.REPORTS.list({ prefix: "zip:", cursor });
    for (const k of page.keys) stored += Number(k.metadata && k.metadata.bytes) || 0;
    cursor = page.list_complete === false ? page.cursor : null;
  } while (cursor);
  const { u } = await usage(env, now);
  u.stored = stored;
  await env.REPORTS.put("usage", JSON.stringify(u));
  return stored;
}

// --------------------------------------------------------------- GitHub clean-up
const tombstone = (code, why) => `Report **${code}**: ${why}\n\n${PURGED}`;
async function blankPrivate(env, code, number, why) {
  await unlessGone(github(env, "PATCH", `/repos/${env.PRIVATE_REPO}/issues/${number}`,
    { title: `${code} [${why.startsWith("deleted") ? "deleted" : "expired"}]`, body: tombstone(code, why), state: "closed" }));
}
async function blankPublic(env, number) {
  await unlessGone(github(env, "PATCH", `/repos/${env.PUBLIC_REPO}/issues/${number}`,
    { title: "[deleted] Report removed by the reporter", body: "The reporter deleted this report.", state: "closed" }));
}
// daily (cron in wrangler.toml): private issues older than 90 days lose their details.
// Oldest first, from the page where the last run stopped ("purge_page": the
// pages before it hold only old issues already done; one page back in case
// issues were deleted by hand), at most 10 pages a day.
async function purgeOld(env, now) {
  const before = new Date(now - TTL * 1000).toISOString();
  let done = 0;
  const start = Math.max(1, Number(await env.REPORTS.get("purge_page") || 1) - 1);
  let clean = start, contiguous = true;
  for (let page = start; page < start + 10; page++) {
    const list = await github(env, "GET", `/repos/${env.PRIVATE_REPO}/issues?state=all&sort=created&direction=asc&per_page=100&page=${page}`);
    if (!list.length) break;
    let young = false;
    for (const it of list) {
      if (it.pull_request) continue;              // listed with the issues
      if (it.created_at >= before) { young = true; break; }
      const m = /<!-- pc-report:(PC-[A-Z2-9]{4}-[A-Z2-9]{4}) -->/.exec(it.body || "");
      if (!m || (it.body || "").includes(PURGED)) continue;
      await blankPrivate(env, m[1], it.number, "details removed after 90 days, as promised to the reporter.");
      done++;
    }
    if (contiguous && !young && list.length === 100) clean = page + 1;
    else contiguous = false;
    if (young) break;
  }
  if (clean > start + 1) await env.REPORTS.put("purge_page", String(clean));
  return done;
}

// --------------------------------------------------------------- handlers
async function postReport(req, env, ctx, now) {
  const len = Number(req.headers.get("Content-Length") || 0);
  if (len > MAX_ZIP + 64e3) return fail(413, "report too big");
  const client = clientKey(req);
  if (await limited(env.LIMITER, client)) return fail(429, "too many reports, try again in a minute");
  const use = await usage(env, now);
  if (use.day.n >= DAILY_CAP || use.day.bytes >= MAX_DAY_BYTES || use.stored >= MAX_STORED)
    return fail(503, "the service has had too many reports today, try tomorrow or save the ZIP");
  if (!len) return fail(411, "length required");
  if (share(client, use.today) + len > CLIENT_DAY_BYTES)
    return fail(429, "too much data from your connection today, try tomorrow or save the ZIP");
  let form;
  try { form = await req.formData(); } catch (err) { return fail(400, "bad form"); }
  // everything that costs nothing is checked before the proof of work is spent (a KV write)
  const meta = readMeta(form.get("meta"));
  if (!meta) return fail(400, "bad meta");
  const file = form.get("bundle");
  if (!file || typeof file === "string") return fail(400, "no bundle");
  if (file.size > MAX_ZIP) return fail(413, "report too big");
  if (use.stored + file.size > MAX_STORED) return fail(503, "the service is full for now, save the ZIP and send it another way");
  const buf = await file.arrayBuffer();
  let zip;
  try { zip = readZip(buf); } catch (err) { return fail(400, err.message); }
  const why = await checkWork(env, now, form.get("challenge"), form.get("nonce"));
  if (why) return fail(400, why);
  let code;
  for (let i = 0; i < 5 && (!code || await env.REPORTS.get("zip:" + code)); i++) code = randomCode();
  const token = randomToken();
  const info = { v: VERSION, dest: meta.dest, created: new Date(now).toISOString(), del: await sha256(token),
    issue: null, public_issue: null, public: false, bytes: buf.byteLength };
  const origin = new URL(req.url).origin;
  const link = `${origin}/v1/file/${code}?k=${(await hmac(env.HMAC_SECRET, "dl:" + code)).slice(0, 32)}`;
  // the developer must see every report: no issue, no report (nothing is kept)
  try {
    const issue = await github(env, "POST", `/repos/${env.PRIVATE_REPO}/issues`, {
      title: `${code} [${KIND_TAG[meta.kind]}]${meta.dest === "public" ? " [wants public]" : ""} ${issueTitle(meta, "report")}`,
      body: issueText(code, meta, zip, link, false),
      labels: [meta.dest === "public" ? "wants-public" : "private"],
    });
    info.issue = issue.number;
  } catch (err) {
    console.log("issue not created for", code, err.message);
    return fail(502, "the service cannot pass reports on right now; save the ZIP and send it another way");
  }
  // Workers KV free plan: 1000 writes a day, so as few writes as possible
  try {
    await env.REPORTS.put("zip:" + code, buf, { expirationTtl: TTL, metadata: info });
    // what publishing needs, without the contact (that stays in the private issue)
    if (meta.dest === "public") await env.REPORTS.put("meta:" + code, JSON.stringify({ ...meta, contact: "" }), { expirationTtl: TTL });
  } catch (err) {
    console.log("not stored", code, err.message);
    // the ZIP may be stored already: the sender gets no delete token, so it goes now
    try { await env.REPORTS.delete("zip:" + code); await env.REPORTS.delete("meta:" + code); } catch (e2) { /* expires with its TTL */ }
    try { await blankPrivate(env, code, info.issue, "not stored (storage error), the reporter was told it was not sent."); } catch (e2) { /* logged above */ }
    return fail(503, "the service could not store the report; save the ZIP and send it another way");
  }
  share(client, use.today, buf.byteLength);
  use.u.days[use.today] = { n: use.day.n + 1, bytes: use.day.bytes + buf.byteLength };
  use.u.stored = use.stored + buf.byteLength;
  try { await env.REPORTS.put("usage", JSON.stringify(use.u)); } catch (err) { console.log("usage not counted", err.message); }
  return json({ code, delete_token: token, dest: meta.dest });
}

async function getFile(code, url, env) {
  if (!CODE_RX.test(code)) return fail(404, "no such report");
  const k = url.searchParams.get("k") || "";
  if (!same(k, (await hmac(env.HMAC_SECRET, "dl:" + code)).slice(0, 32))) {
    const metadata = await zipInfo(env, code);
    if (!metadata) return fail(404, "no such report");
    if (!metadata.public) return fail(403, "this report is private");
  }
  const value = await env.REPORTS.get("zip:" + code, { type: "arrayBuffer" });
  if (!value) return fail(404, "no such report");
  return new Response(value, { headers: { "Content-Type": "application/zip",
    "Content-Disposition": `attachment; filename="${code}.zip"`, "X-Content-Type-Options": "nosniff", ...CORS } });
}

// the metadata without reading the ZIP
async function zipInfo(env, code) {
  const { value, metadata } = await env.REPORTS.getWithMetadata("zip:" + code, { type: "stream" });
  if (!value) return null;
  if (value.cancel) await value.cancel();
  return metadata || {};
}
async function deleteReport(code, req, env, now) {
  if (!CODE_RX.test(code)) return fail(404, "no such report");
  if (Number(req.headers.get("Content-Length") || 0) > 1000) return fail(413, "bad request");
  let body;
  try { body = JSON.parse((await req.text()).slice(0, 1000)); } catch (err) { return fail(400, "bad request"); }
  const metadata = await zipInfo(env, code);
  if (!metadata) return fail(404, "no such report");
  if (!same(await sha256(String(body && body.token || "")), metadata.del)) return fail(403, "wrong token");
  // a publish running meanwhile sees this and undoes itself (publish below)
  await env.REPORTS.put("gone:" + code, "1", { expirationTtl: TTL });
  // GitHub first: a failure leaves the report in place and the reporter can try again
  try {
    if (metadata.public_issue) await blankPublic(env, metadata.public_issue);
    if (metadata.issue) {
      await blankPrivate(env, code, metadata.issue, "deleted by the reporter; the ZIP is gone.");
      if (metadata.public_issue)
        await unlessGone(github(env, "POST", `/repos/${env.PRIVATE_REPO}/issues/${metadata.issue}/comments`,
          { body: `Public issue #${metadata.public_issue} was emptied. GitHub keeps its edit history: delete that issue by hand (Delete issue at the bottom of its page).` }));
    }
  } catch (err) {
    console.log("delete failed on GitHub", code, err.message);
    return fail(502, "could not delete it on GitHub right now, try again later");
  }
  await env.REPORTS.delete("zip:" + code);
  await env.REPORTS.delete("meta:" + code);
  await addStored(env, now, -(Number(metadata.bytes) || 0));
  return json({ deleted: code });
}

// called by publish.yml (label `publish` in the private repository) or by hand
async function publish(code, req, env) {
  const auth = req.headers.get("Authorization") || "";
  if (!env.ADMIN_TOKEN || !same(auth, "Bearer " + env.ADMIN_TOKEN)) return fail(403, "forbidden");
  if (!CODE_RX.test(code)) return fail(404, "no such report");
  if (await env.REPORTS.get("gone:" + code)) return fail(404, "no such report");
  const { value, metadata } = await env.REPORTS.getWithMetadata("zip:" + code, { type: "arrayBuffer" });
  if (!value) return fail(404, "no such report");
  if (metadata.dest !== "public") return fail(409, "the reporter did not agree to publish this report");
  if (metadata.public_issue) return json({ code, issue: metadata.public_issue });
  const meta = JSON.parse(await env.REPORTS.get("meta:" + code) || "null");
  if (!meta) return fail(409, "report details are missing");
  const zip = readZip(value);
  const link = `${new URL(req.url).origin}/v1/file/${code}`;
  const issue = await github(env, "POST", `/repos/${env.PUBLIC_REPO}/issues`, {
    title: `[${KIND_TAG[meta.kind] || "test"}] ${issueTitle(meta, code)}`,
    body: issueText(code, meta, zip, link, true) + "\n\n_Sent from the web panel without a GitHub account; the reporter can delete it._",
  });
  // From here on every way out either records the issue or empties it: nobody
  // could delete an issue the report does not know about.
  const undo = async (status, error) => {
    try { await blankPublic(env, issue.number); } catch (err) {
      console.log("public issue left behind", code, issue.number, err.message);
      return fail(500, `${error}; public issue #${issue.number} could not be emptied, do it by hand`);
    }
    return fail(status, error);
  };
  const info = { ...metadata, public: true, public_issue: issue.number };
  // a published report stays until the reporter or the developer deletes it
  try {
    // deleted while the issue was being created
    if (!await zipInfo(env, code)) return await undo(409, "the reporter deleted the report meanwhile");
    await env.REPORTS.put("zip:" + code, value, { metadata: info });
    await env.REPORTS.put("meta:" + code, JSON.stringify({ ...meta, contact: "" }));
  } catch (err) {
    // not recorded: a retry would post a second issue and a delete could not find this one
    console.log("publish not recorded", code, err.message);
    return await undo(503, "could not record the publication, try again");
  }
  // deleted while publishing (the delete may have read the old metadata): undo
  if (await env.REPORTS.get("gone:" + code)) {
    await env.REPORTS.delete("zip:" + code);
    await env.REPORTS.delete("meta:" + code);
    return await undo(409, "the reporter deleted the report meanwhile");
  }
  return json({ code, issue: issue.number, url: issue.html_url });
}

export default {
  async scheduled(event, env, ctx) {
    const now = Date.now();
    ctx.waitUntil(Promise.allSettled([
      purgeOld(env, now).then(n => console.log("purged", n)),
      recount(env, now).then(n => console.log("bytes stored", n)),
    ]).then(rs => { for (const r of rs) if (r.status === "rejected") console.log("daily job failed", r.reason && r.reason.message); }));
  },
  async fetch(req, env, ctx) {
    const url = new URL(req.url), now = Date.now();
    if (req.method === "OPTIONS") return new Response(null, { status: 204, headers: CORS });
    try {
      // sending has its own limit, publishing its token
      if (url.pathname.startsWith("/v1/") && !/^\/v1\/(report$|publish\/)/.test(url.pathname)
        && await limited(env.READ_LIMITER, clientKey(req))) return fail(429, "too many requests, try again in a minute");
      if (req.method === "GET" && url.pathname === "/v1/challenge") return json(await challenge(env, now));
      if (req.method === "POST" && url.pathname === "/v1/report") return await postReport(req, env, ctx, now);
      let m = /^\/v1\/file\/([^/]+)$/.exec(url.pathname);
      if (req.method === "GET" && m) return await getFile(m[1], url, env);
      m = /^\/v1\/report\/([^/]+)\/delete$/.exec(url.pathname);
      if (req.method === "POST" && m) return await deleteReport(m[1], req, env, now);
      m = /^\/v1\/publish\/([^/]+)$/.exec(url.pathname);
      if (req.method === "POST" && m) return await publish(m[1], req, env);
      if (req.method === "GET" && url.pathname === "/")
        return new Response("phase_correction report relay. Source: https://github.com/tetsu97/klipper-phase-correction/tree/main/relay\n",
          { headers: { "Content-Type": "text/plain", ...CORS } });
      return fail(404, "not found");
    } catch (err) {
      console.log("error", err && err.stack || err);
      return fail(500, "server error");
    }
  },
};
