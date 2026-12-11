# Report relay

The web panel's *Past tests* → **Report** builds one ZIP in the browser: the
picked test reports (paths, URLs, IP and MAC addresses, serial ports and the
printer's name removed), optionally the plugin's state, the profile, the
measurement settings and a cleaned `klippy.log`, and a comment. The
user sees every file and its content first. **Save ZIP** keeps it on the
device; **Send** (only when the panel has a relay address) uploads it here,
to a [Cloudflare Worker](worker.js) on the free plan, with no account needed
on the user's side.

## What happens to a report

| | Only the developer | Public on GitHub |
|---|---|---|
| Stored | the ZIP in Workers KV, deleted after 90 days | the same until published; published reports stay until deleted |
| Issue | in the private repository (`PRIVATE_REPO`), label `private`; after 90 days a daily cron job blanks it (title and body: printer, comment, contact) | in the private repository, label `wants-public`; blanked after 90 days like a private one |
| Published | never | when the developer adds the label `publish`: an issue in `PUBLIC_REPO` with the tests, the comment and a download link, **without the contact** |
| Download | signed link in the private issue only | the same; after publishing, the public link |
| Delete | the panel that sent it (it keeps the report code and a delete token in the browser): blanks and closes the private issue, then removes the ZIP | the same; the public issue is emptied and closed. GitHub keeps an issue's edit history, so the developer deletes the public issue by hand (the relay leaves a note in the private issue) |

The relay keeps no IP addresses (the rate limits use the address, and the
Worker's memory holds the bytes per sender for the day; neither is stored), sets no cookies and has no other data than the ZIP and the form
fields (destination, kind, printer, title, what the panel found on the
printer, tests summary, comment, contact); the contact is only in the
private issue, never in what is kept for publishing. The data is at
Cloudflare (the Worker and KV) and GitHub (the issues). It accepts only the
panel's format: an uncompressed ZIP of at most 20 MB and 64 files
(`.json`, `.png`, `.txt`, `.log`, plain names) whose `manifest.json` lists
exactly those files and sizes. A small proof of work (a second or two in the
browser) replaces a CAPTCHA, so the panel loads no third-party script; there
are rate limits per client (5 reports and 60 other requests a minute, about
45 MB a day, counted per running instance of the Worker) and limits for the whole service (200 reports and 150 MB a day,
800 MB kept; KV's free plan has 1 GB and 1000 writes, 1000 deletes and 1000
list calls a day, a report costs 3 writes, only the daily job lists). These
slow a sender down but are no hard barrier: somebody determined can still use
up a day's limits, the panel then says to save the ZIP. A report is refused, not kept,
when the issue cannot be created (GitHub down, token expired): the panel
tells the sender to save the ZIP.

User text goes into code blocks in the issues (no markdown, links or
@mentions); the plugin version, the only field outside one, must be a plain
version string. Treat every received ZIP as untrusted: open the JSON files
with a text editor or the panel, never run anything from a report.

## Setup (once)

1. A free Cloudflare account. On the computer with this repository:
   `cd relay && npx wrangler login`.
2. Storage: `npx wrangler kv namespace create REPORTS`, put the printed `id`
   into `wrangler.toml`.
3. A **private** GitHub repository for the reports (`PRIVATE_REPO` in
   `wrangler.toml`) with the labels `private`, `wants-public` and `publish`.
4. A fine-grained GitHub token (Settings → Developer settings → Fine-grained
   tokens): repository access only to the private and the public repository,
   permission *Issues: Read and write*. Then the secrets:

   ```sh
   npx wrangler secret put GITHUB_TOKEN      # the token
   openssl rand -hex 32 | npx wrangler secret put HMAC_SECRET
   openssl rand -hex 32 > admin-token.txt      # keep it for step 6, then delete the file
   npx wrangler secret put ADMIN_TOKEN < admin-token.txt
   ```

5. `npx wrangler@4 deploy` (version 3 drops the rate limits) prints the
   address (`https://pc-reports.<account>.workers.dev`) and must list the
   bindings `LIMITER`, `READ_LIMITER` and `ONCE`.
6. In the private repository: copy [publish.yml](publish.yml) to
   `.github/workflows/`, add the variable `RELAY_URL` (the address) and the
   secret `RELAY_ADMIN_TOKEN` (the `ADMIN_TOKEN`).
7. Set `REPORT_API` in `web/index.html` to `<address>/v1` (the project's
   relay: `https://pc-reports.phasecorrection.workers.dev/v1`). Empty, the
   panel only saves the ZIP.

The GitHub token expires on the date chosen when it was created. Before
that, create a new one and repeat `npx wrangler secret put GITHUB_TOKEN`
(on macOS, copy it and run `pbpaste | npx wrangler secret put GITHUB_TOKEN`,
so it never appears on screen). An expired token makes every *Send* fail
with a message to save the ZIP; nothing is lost silently. Logs of the
Worker: Cloudflare dashboard → Workers → pc-reports → Logs.

## API

| | |
|---|---|
| `GET /v1/challenge` | `{challenge, bits}` for the proof of work |
| `POST /v1/report` | form: `challenge`, `nonce`, `meta` (JSON: `dest` `private`/`public`, `kind` `result`/`problem`/`question`, `printer`, `title`, `detected`, `plugin`, `summary` [lines], `comment`, `contact`), `bundle` (the ZIP) → `{code, delete_token, dest}` |
| `POST /v1/report/<code>/delete` | JSON `{token}` (at most 1 kB) |
| `GET /v1/file/<code>?k=<signature>` | the ZIP (no signature needed once published) |
| `POST /v1/publish/<code>` | `Authorization: Bearer <ADMIN_TOKEN>`; only for `dest: public` |
| cron (daily, `wrangler.toml`) | blanks private issues older than 90 days, counts the stored bytes again |

Test: `node relay/test_worker.mjs` (the panel's own ZIP writer, an in-memory
KV and a fake GitHub API).
