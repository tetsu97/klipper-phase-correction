#!/bin/bash
# Install the phase_correction plugin into Kalico or Klipper (one symlink;
# no tracked Klipper file is changed) and register it with Moonraker's
# update manager, so updates show up in Mainsail/Fluidd.
#   ./install.sh                  install / update, with the web panel
#                                 (web/install-panel.sh: nginx location and
#                                 Mainsail sidebar item; skipped with a
#                                 note when nginx or its site is missing)
#   ./install.sh --no-panel       without the web panel
#   ./install.sh --no-moonraker   do not touch moonraker.conf
#   ./install.sh -u               remove the link, the update entry and the
#                                 web panel (-u --no-panel keeps the panel)
#   ./install.sh --check          why Moonraker does not offer updates
#   ./install.sh --version v0.9.0 install that release and pin Moonraker's
#                                 updates to it (pinned_commit)
#   ./install.sh --version main   back to the newest commit, no pin
#   ./install.sh --force          also while a print or measurement runs
#   ./install.sh --channel beta   update channel of the Moonraker entry:
#                                 stable (default: tagged releases only),
#                                 beta (also -beta.N pre-releases) or dev
#                                 (every commit on main); also changes the
#                                 channel of an entry install.sh added before.
#                                 A new installation starts on the newest
#                                 release of its channel (dev: stays on main)
#   ./install.sh --matplotlib     also install matplotlib into Klipper's
#                                 Python (optional: the PNG graphs of the
#                                 reports; asked when run in a terminal;
#                                 --no-matplotlib: do not ask)
# Klipper is not restarted: add (or remove) the [phase_correction] section in
# printer.cfg first, then restart Klipper once. Moonraker is restarted (over
# its API) only when moonraker.conf was changed.
#   KLIPPER_PATH=/path/to/klipper   non-default Klipper/Kalico checkout
#   MOONRAKER_CONF=/path/moonraker.conf  if it is not in the config directory
#   MOONRAKER=http://host:port      another Moonraker (default localhost:7125)
#   NO_RESTART=1                    do not restart Moonraker after a change
set -eu
KLIPPER_PATH=${KLIPPER_PATH:-"${HOME}/klipper"}
MOONRAKER=${MOONRAKER:-"http://localhost:7125"}
# PC_SRC: the checkout, when this script runs from elsewhere (see --version)
SRC_PATH=${PC_SRC:-$(cd "$(dirname "$0")" && pwd)}
PKG=phase_correction
LINK_TARGET="${SRC_PATH}/${PKG}"
SECTION="[update_manager phase_correction]"
BEGIN="# >>> phase_correction update entry (added by install.sh) >>>"
END="# <<< phase_correction update entry <<<"

UNINSTALL=0; MOONRAKER_REG=1; PANEL=1; CHECK=0; VERSION=""; FORCE=0; MPL=""; CHANNEL=""
while [ $# -gt 0 ]; do
    case "$1" in
        -u) UNINSTALL=1 ;;
        --check) CHECK=1 ;;
        --no-moonraker) MOONRAKER_REG=0 ;;
        --panel) PANEL=1 ;;             # the default; kept for old docs
        --no-panel) PANEL=0 ;;
        --force) FORCE=1 ;;
        --channel)
            [ $# -ge 2 ] || { echo "[ERROR] --channel needs stable, beta or dev"; exit 1; }
            CHANNEL=$2; shift ;;
        --channel=*) CHANNEL=${1#--channel=} ;;
        --matplotlib) MPL=1 ;;
        --no-matplotlib) MPL=0 ;;
        --version)
            [ $# -ge 2 ] || { echo "[ERROR] --version needs a tag (v0.9.0) or main"; exit 1; }
            VERSION=$2; shift ;;
        --version=*) VERSION=${1#--version=} ;;
        *) echo "[ERROR] unknown option $1 (see the header of $0)"; exit 1 ;;
    esac
    shift
done

# matplotlib draws the reports' PNG graphs (optional: the web panel shows
# every result without it; the PNG is for sharing)
matplotlib_check() {
    local pip
    pip="$(dirname "${PY}")/pip"
    "${PY}" -c 'import matplotlib.pyplot' 2>/dev/null && return 0
    if [ -z "${MPL}" ] && [ -t 0 ] && [ -t 1 ]; then
        echo "[NOTE] matplotlib is not installed in ${PY}: the reports get no" \
             "PNG graphs (optional; the web panel shows every result without it)."
        printf "Install matplotlib now (%s install matplotlib; on a 32-bit Raspberry Pi OS this can take long)? [y/N] " "${pip}"
        read -r answer || answer=""
        case "${answer}" in [yY]*) MPL=1 ;; *) MPL=0 ;; esac
    fi
    if [ "${MPL}" = 1 ]; then
        echo "[INSTALL] matplotlib into ${PY}"
        if "${pip}" install matplotlib && "${PY}" -c 'import matplotlib.pyplot'; then
            echo "[INSTALL] matplotlib ok: the web panel's Draw PNG (or" \
                 "PHASE_CORRECTION_PLOT) draws the PNG of existing reports"
        else
            echo "[WARN] matplotlib could not be installed; the PNG graphs" \
                 "stay off (optional, everything else works)"
        fi
    else
        echo "[NOTE] no matplotlib in ${PY}: no PNG graphs of the reports" \
             "(optional). Later: ${pip} install matplotlib or" \
             "./install.sh --matplotlib"
    fi
}

case "${CHANNEL}" in
    ""|stable|beta|dev) ;;
    *) echo "[ERROR] --channel: stable, beta or dev (not ${CHANNEL})"; exit 1 ;;
esac

if [ "$(id -u)" -eq 0 ]; then
    echo "[ERROR] Run install.sh as the account that owns Klipper."
    echo "Root-only printer firmware is unsupported. See docs/installation.md."
    exit 1
fi
if [ ! -f "${KLIPPER_PATH}/klippy/klippy.py" ]; then
    echo "[ERROR] no Klipper/Kalico checkout at ${KLIPPER_PATH}" \
         "(set KLIPPER_PATH)"; exit 1
fi
if [ -d "${KLIPPER_PATH}/klippy/plugins" ]; then
    DEST="${KLIPPER_PATH}/klippy/plugins"      # Kalico
else
    DEST="${KLIPPER_PATH}/klippy/extras"       # Klipper
fi
LINK="${DEST}/${PKG}"

# Is $1 our own link (a symlink resolving to this checkout)?
ours() {
    [ -L "$1" ] && [ "$(readlink -f "$1")" = "$(readlink -f "${LINK_TARGET}")" ]
}
# Refuse to touch anything at $1 that we did not create.
check_foreign() {
    if [ -e "$1" ] || [ -L "$1" ]; then
        if ! ours "$1"; then
            echo "[ERROR] $1 exists and is not a link to ${LINK_TARGET};" \
                 "remove it by hand if it is an old copy"; exit 1
        fi
    fi
}

api() {   # api GET|POST /path -> body on stdout, nothing if Moonraker is down
    curl -s --max-time 5 -X "$1" "${MOONRAKER}$2" 2>/dev/null || true
}
# moonraker.conf: explicit, else in Moonraker's "config" root, else the default
moonraker_conf() {
    if [ -n "${MOONRAKER_CONF:-}" ]; then echo "${MOONRAKER_CONF}"; return; fi
    local root
    root=$(api GET /server/files/roots | python3 -c '
import sys, json
for r in json.load(sys.stdin)["result"]:
    if r["name"] == "config": print(r["path"])' 2>/dev/null || true)
    echo "${root:-${HOME}/printer_data/config}/moonraker.conf"
}
restart_moonraker() {
    if [ -n "${NO_RESTART:-}" ]; then
        echo "[MOONRAKER] NO_RESTART set: restart Moonraker yourself"; return
    fi
    if [ -n "$(api POST /server/restart)" ]; then
        echo "[MOONRAKER] restarted; the plugin appears in the update list"
    else
        echo "[WARN] could not restart Moonraker over ${MOONRAKER}; restart it" \
             "yourself (sudo systemctl restart moonraker)"
    fi
}
backup() { cp -p "$1" "$1.bak-phase-correction-$(date +%Y%m%d-%H%M%S)"; }

# Refuse while a print or a phase correction measurement runs: Moonraker
# would restart Klipper after the update, and a changed plugin under a
# running Klipper is only picked up at that restart anyway.
check_idle() {
    local q state busy
    q=$(api GET "/printer/objects/query?print_stats=state&phase_correction=progress")
    if [ -z "${q}" ]; then
        # Klipper may still be printing from its SD card without Moonraker
        echo "[ERROR] Moonraker not reachable at ${MOONRAKER}: cannot check" \
             "that the printer is idle. Start Moonraker (or set MOONRAKER=)," \
             "or run with --force if you know it is idle"; exit 1
    fi
    state=$(echo "${q}" | python3 -c '
import sys, json
s = json.load(sys.stdin).get("result", {}).get("status", {})
busy = (s.get("phase_correction") or {}).get("progress")
print(s.get("print_stats", {}).get("state", "?"), "measuring" if busy else "-")' \
        2>/dev/null || echo "? -")
    busy=${state#* }; state=${state%% *}
    if [ "${state}" = printing ] || [ "${state}" = paused ] || [ "${state}" = "?" ] \
            || [ "${busy}" = measuring ]; then
        if [ "${FORCE}" = 1 ]; then
            echo "[WARN] printer is ${state}${busy:+ / ${busy}}; --force given"
        else
            echo "[ERROR] the printer is busy (print: ${state}," \
                 "phase correction: ${busy}); run again when it is idle" \
                 "(or --force)"; exit 1
        fi
    fi
}

# --version: put the checkout on that tag (or back on the newest commit of
# its branch); the branch stays checked out, Moonraker refuses detached heads
checkout_version() {
    local branch sha remote
    branch=$(git -C "${SRC_PATH}" rev-parse --abbrev-ref HEAD 2>/dev/null || true)
    if [ -z "${branch}" ] || [ "${branch}" = HEAD ]; then
        echo "[ERROR] ${SRC_PATH} is not a git checkout on a branch"; exit 1
    fi
    if [ -n "$(git -C "${SRC_PATH}" status --porcelain --untracked-files=no)" ]; then
        echo "[ERROR] ${SRC_PATH} has local changes; commit or discard" \
             "them first (git -C ${SRC_PATH} status)"; exit 1
    fi
    remote=$(git -C "${SRC_PATH}" config "branch.${branch}.remote" || echo origin)
    git -C "${SRC_PATH}" fetch --quiet --tags "${remote}" || \
        echo "[WARN] git fetch ${remote} failed; using the tags and commits" \
             "already in ${SRC_PATH}"
    if [ "${VERSION}" = "${branch}" ] || [ "${VERSION}" = main ]; then
        sha=$(git -C "${SRC_PATH}" rev-parse "${remote}/${branch}")
        PIN=""
    else
        if ! sha=$(git -C "${SRC_PATH}" rev-parse -q --verify "refs/tags/${VERSION}^{commit}"); then
            echo "[ERROR] no release ${VERSION}; available:" \
                 "$(git -C "${SRC_PATH}" tag -l 'v*' --sort=-v:refname | head -8 | tr '\n' ' ')"
            exit 1
        fi
        PIN=${sha}
        if ! git -C "${SRC_PATH}" show "${sha}:install.sh" | grep -q -- '--version)'; then
            echo "[NOTE] ${VERSION} is older than install.sh --version; to" \
                 "return to the newest version later:"
            UNPIN="PC_SRC=${SRC_PATH} bash <(git -C ${SRC_PATH} show ${remote}/${branch}:install.sh) --version main"
            echo "  ${UNPIN}"
        fi
    fi
    # commits made here and on no remote branch or tag would be lost by the
    # reset (local work): refuse, the user keeps them first
    local own
    own=$(git -C "${SRC_PATH}" rev-list --count HEAD --not --remotes --tags 2>/dev/null || echo 0)
    if [ "${own}" != 0 ]; then
        echo "[ERROR] ${SRC_PATH} has ${own} local commit(s) on no remote" \
             "branch or tag; keep them first (e.g. git -C ${SRC_PATH} branch" \
             "my-work), then switch back to ${branch} at its remote state" \
             "(git -C ${SRC_PATH} reset --hard ${remote}/${branch}) and run" \
             "this again"
        exit 1
    fi
    git -C "${SRC_PATH}" reset --quiet --hard "${sha}"
    echo "[VERSION] ${SRC_PATH} at ${VERSION} ($(git -C "${SRC_PATH}" describe --tags --always))"
}
# A new installation (no link, no update entry yet) starts on the newest
# release of its channel: a fresh clone is on main, which also holds beta
# and unreleased commits, and from there Moonraker's channel stable offers
# nothing until the next release.  Existing installations are not moved.
start_on_release() {
    local conf branch remote channel=${CHANNEL:-stable} sha tag
    local release='^v[0-9]+\.[0-9]+\.[0-9]+$'
    [ "${channel}" != dev ] || return 0
    if [ -e "${LINK}" ] || [ -L "${LINK}" ]; then return 0; fi
    conf=$(moonraker_conf)
    if [ -f "${conf}" ] && grep -qF "${SECTION}" "${conf}"; then return 0; fi
    branch=$(git -C "${SRC_PATH}" rev-parse --abbrev-ref HEAD 2>/dev/null || true)
    [ "${branch}" = main ] || return 0          # a development checkout
    remote=$(git -C "${SRC_PATH}" config "branch.${branch}.remote" || echo origin)
    git -C "${SRC_PATH}" fetch --quiet --tags "${remote}" 2>/dev/null || true
    # newest first by date, as Moonraker picks them
    [ "${channel}" = stable ] || release='^v[0-9]+\.[0-9]+\.[0-9]+(-(beta|rc)\.[0-9]+)?$'
    tag=$(git -C "${SRC_PATH}" for-each-ref --sort=-creatordate \
              --merged="${remote}/${branch}" \
              --format='%(refname:strip=2)' refs/tags 2>/dev/null | \
          grep -E "${release}" | sed -n 1p || true)
    if [ -z "${tag}" ]; then
        echo "[NOTE] no ${channel} release found in ${SRC_PATH}; installing" \
             "its current commit"; return 0
    fi
    sha=$(git -C "${SRC_PATH}" rev-parse "refs/tags/${tag}^{commit}")
    [ "${sha}" != "$(git -C "${SRC_PATH}" rev-parse HEAD)" ] || return 0
    if [ -n "$(git -C "${SRC_PATH}" status --porcelain --untracked-files=no)" ] || \
            [ "$(git -C "${SRC_PATH}" rev-list --count HEAD --not --remotes --tags)" != 0 ]; then
        echo "[NOTE] ${SRC_PATH} has local changes or commits: installing it" \
             "as it is, not the ${channel} release ${tag}"; return 0
    fi
    git -C "${SRC_PATH}" reset --quiet --hard "${sha}"
    echo "[VERSION] newest ${channel} release: ${tag} (--channel beta: the" \
         "newest beta; --channel dev: the newest commit)"
}
# Write (or drop) pinned_commit in our update entry
set_pin() {
    local conf
    conf=$(moonraker_conf)
    [ -f "${conf}" ] && grep -qF "${BEGIN}" "${conf}" || return 0
    if grep -q "^pinned_commit: ${PIN:-none}\$" "${conf}"; then return 0; fi
    if [ -z "${PIN}" ] && ! awk -v b="${BEGIN}" -v e="${END}" \
            '$0==b{f=1} $0==e{f=0} f && /^pinned_commit:/{x=1} END{exit !x}' "${conf}"; then
        return 0
    fi
    backup "${conf}"
    awk -v b="${BEGIN}" -v e="${END}" -v pin="${PIN}" '
        $0 == b { f = 1 }
        f && /^pinned_commit:/ { next }
        f && $0 == e { if (pin != "") print "pinned_commit: " pin; f = 0 }
        { print }' "${conf}" > "${conf}.tmp" && mv "${conf}.tmp" "${conf}"
    if [ -n "${PIN}" ]; then
        echo "[MOONRAKER] updates pinned to ${VERSION} (${PIN:0:8}); back" \
             "to the newest: ${UNPIN:-./install.sh --version main}"
    else
        echo "[MOONRAKER] update pin removed"
    fi
    restart_moonraker
}

# Add the [update_manager phase_correction] entry (once). Uses this
# checkout's path and its git remote, so a deploy-key alias keeps working.
register_moonraker() {
    local conf origin branch path
    conf=$(moonraker_conf)
    if [ ! -f "${conf}" ]; then
        echo "[WARN] ${conf} not found; add moonraker-update.conf by hand" \
             "(or set MOONRAKER_CONF=)"; return
    fi
    if grep -qF "${SECTION}" "${conf}"; then
        echo "[MOONRAKER] ${SECTION} already in ${conf}"
        set_channel "${conf}"
        return
    fi
    grep -qE '^\[update_manager\]' "${conf}" || \
        echo "[WARN] ${conf} has no [update_manager] section; Moonraker's" \
             "update manager may be disabled"
    origin=$(git -C "${SRC_PATH}" remote get-url origin 2>/dev/null || true)
    branch=$(git -C "${SRC_PATH}" rev-parse --abbrev-ref HEAD 2>/dev/null || true)
    if [ -z "${origin}" ] || [ -z "${branch}" ] || [ "${branch}" = HEAD ]; then
        echo "[WARN] ${SRC_PATH} is not a git checkout on a branch; no" \
             "update entry added"; return
    fi
    path=${SRC_PATH/#${HOME}/\~}
    backup "${conf}"
    # appended to a copy, then moved over: never a half-written config
    cp -p "${conf}" "${conf}.tmp"
    {
        echo ""
        echo "${BEGIN}"
        echo "${SECTION}"
        echo "type: git_repo"
        echo "path: ${path}"
        echo "origin: ${origin}"
        echo "primary_branch: ${branch}"
        # stable: tagged releases only; beta: also vX.Y.Z-beta.N; dev: main
        echo "channel: ${CHANNEL:-stable}"
        echo "managed_services: klipper"
        echo "info_tags:"
        echo "  desc=Phase correction (Klipper plugin)"
        [ -z "${PIN:-}" ] || echo "pinned_commit: ${PIN}"
        echo "${END}"
    } >> "${conf}.tmp" && mv "${conf}.tmp" "${conf}"
    echo "[MOONRAKER] added ${SECTION} to ${conf} (backup next to it)"
    restart_moonraker
}
# the channel of an entry this script added (between the markers);
# without --channel only reports it
set_channel() {
    local conf=$1 cur
    cur=$(python3 - "${conf}" "${BEGIN}" "${END}" <<'PY'
import sys
path, begin, end = sys.argv[1:]
lines = open(path).read().split("\n")
if begin in lines and end in lines[lines.index(begin):]:
    i = lines.index(begin)
    for x in lines[i:lines.index(end, i)]:
        if x.split(":")[0].strip() == "channel":
            print(x.split(":", 1)[1].strip())
            break
    else:
        print("dev")              # Moonraker's default for git_repo
else:
    print("?")                    # added by hand: not touched
PY
)
    if [ "${cur}" = "?" ]; then
        [ -n "${CHANNEL}" ] && echo "[NOTE] the entry was not added by" \
            "install.sh; set 'channel: ${CHANNEL}' in it by hand"
        return 0
    fi
    if [ -z "${CHANNEL}" ] || [ "${CHANNEL}" = "${cur}" ]; then
        echo "[MOONRAKER] update channel: ${cur}"
        [ "${cur}" = dev ] && [ -z "${CHANNEL}" ] && echo "[NOTE] channel dev" \
            "offers every commit on main; for tagged releases only:" \
            "./install.sh --channel stable"
        return 0
    fi
    backup "${conf}"
    python3 - "${conf}" "${BEGIN}" "${END}" "${CHANNEL}" <<'PY'
import sys
path, begin, end, channel = sys.argv[1:]
lines = open(path).read().split("\n")
i = lines.index(begin)
j = lines.index(end, i)
for k in range(i, j):
    if lines[k].split(":")[0].strip() == "channel":
        lines[k] = "channel: " + channel
        break
else:
    lines.insert(j, "channel: " + channel)
open(path, "w").write("\n".join(lines))
PY
    echo "[MOONRAKER] update channel ${cur} -> ${CHANNEL} (backup next to it)"
    restart_moonraker
}
unregister_moonraker() {
    local conf
    conf=$(moonraker_conf)
    [ -f "${conf}" ] || return 0
    if grep -qF "${BEGIN}" "${conf}"; then
        # only a complete marker pair is removed: a lone begin marker (end
        # deleted by hand) would otherwise take the rest of the file along
        python3 - "${conf}" "${BEGIN}" "${END}" <<'PY' || {
import sys
path, begin, end = sys.argv[1:]
lines = open(path).read().split("\n")
if begin not in lines or end not in lines[lines.index(begin):]:
    sys.exit(1)
PY
            echo "[NOTE] ${conf}: the end marker of the phase_correction" \
                 "entry is missing; remove the entry by hand"
            return 0; }
        backup "${conf}"
        python3 - "${conf}" "${BEGIN}" "${END}" <<'PY'
import sys
path, begin, end = sys.argv[1:]
lines = open(path).read().split("\n")
i = lines.index(begin)
j = lines.index(end, i)
if i and lines[i - 1] == "":
    i -= 1
open(path, "w").write("\n".join(lines[:i] + lines[j + 1:]))
PY
        echo "[MOONRAKER] removed ${SECTION} from ${conf} (backup next to it)"
        restart_moonraker
    elif grep -qF "${SECTION}" "${conf}"; then
        echo "[NOTE] ${SECTION} in ${conf} was added by hand; remove it" \
             "yourself and restart Moonraker"
    fi
}

# Read-only diagnosis of Moonraker updates (plus one update check = git
# fetch, which is what Mainsail's refresh button does).
check_updates() {
    local conf origin cfg_origin cfg_channel tag st ok=1
    conf=$(moonraker_conf)
    origin=$(git -C "${SRC_PATH}" remote get-url origin 2>/dev/null || true)
    echo "checkout:   ${SRC_PATH}"
    echo "git remote: ${origin:-none}"
    echo "branch:     $(git -C "${SRC_PATH}" rev-parse --abbrev-ref HEAD 2>/dev/null)"
    if [ ! -f "${conf}" ]; then
        echo "[PROBLEM] ${conf} not found (set MOONRAKER_CONF=)"; return 1
    fi
    if ! grep -qF "${SECTION}" "${conf}"; then
        echo "[PROBLEM] ${SECTION} is not in ${conf}: run ./install.sh" \
             "(it adds it) or add moonraker-update.conf by hand"; ok=0
    else
        cfg_origin=$(awk -v s="${SECTION}" '
            $0 == s { f = 1; next } /^\[/ { f = 0 }
            f && /^origin *:/ { sub(/^origin *: */, ""); print; exit }' "${conf}")
        echo "configured origin: ${cfg_origin:-none}"
        cfg_channel=$(awk -v s="${SECTION}" '
            $0 == s { f = 1; next } /^\[/ { f = 0 }
            f && /^channel *:/ { sub(/^channel *: */, ""); print; exit }' "${conf}")
        echo "update channel: ${cfg_channel:-dev (not set: the Moonraker default)}"
        case "${cfg_channel:-dev}" in
            stable|beta)
                # Moonraker offers a tag only if it contains the current
                # commit: on a commit after the newest release nothing
                # shows up until the next release (not a fault)
                tag=$(git -C "${SRC_PATH}" describe --tags --abbrev=0 \
                      2>/dev/null || true)
                if [ -n "${tag}" ] && [ "$(git -C "${SRC_PATH}" rev-list \
                        --count "${tag}..HEAD" 2>/dev/null || echo 0)" != 0 ]; then
                    echo "[NOTE] the checkout is past the newest release" \
                         "${tag}: channel ${cfg_channel} offers the next" \
                         "release, not the commits in between"
                fi ;;
            dev) ;;
            *) echo "[PROBLEM] channel: ${cfg_channel} in ${SECTION}; use" \
                    "stable, beta or dev"; ok=0 ;;
        esac
        if [ -n "${origin}" ] && [ "${cfg_origin}" != "${origin}" ]; then
            echo "[PROBLEM] origin in ${conf} differs from the checkout's git" \
                 "remote; Moonraker marks the repo invalid. Set origin:" \
                 "${origin} and restart Moonraker"; ok=0
        fi
    fi
    if ! GIT_TERMINAL_PROMPT=0 GIT_SSH_COMMAND="ssh -o BatchMode=yes" \
            git -C "${SRC_PATH}" fetch --dry-run origin >/dev/null 2>&1; then
        echo "[PROBLEM] git fetch fails or needs a password/key prompt" \
             "(network? origin moved?); Moonraker cannot update." \
             "Try: git -C ${SRC_PATH} fetch origin"; ok=0
    fi
    [ -n "$(git -C "${SRC_PATH}" status --porcelain -uno)" ] && {
        echo "[PROBLEM] the checkout has local changes; Moonraker refuses" \
             "to update a dirty repo (git status)"; ok=0; }
    # the refresh fetches; wait for it, the status is not final before
    curl -s --max-time 90 -X POST \
        "${MOONRAKER}/machine/update/refresh?name=phase_correction" \
        >/dev/null 2>&1 || true
    st=$(api GET /machine/update/status | python3 -c '
import sys, json
try:
    v = json.load(sys.stdin)["result"]["version_info"].get("phase_correction")
except Exception:
    print("Moonraker not reachable"); sys.exit()
if not v:
    print("Moonraker has no phase_correction entry (restart Moonraker?)")
else:
    print("moonraker: valid=%s dirty=%s detached=%s version=%s remote=%s" % (
        v.get("is_valid"), v.get("is_dirty"), v.get("detached"),
        v.get("version"), v.get("remote_version")))
    for k in ("warnings", "anomalies", "git_messages"):
        for m in v.get(k) or []:
            print("  %s: %s" % (k, m))' 2>/dev/null || true)
    echo "${st:-Moonraker not reachable}"
    echo "Note: Moonraker looks for updates by itself only every" \
         "refresh_interval (default 672 h = 4 weeks); press the refresh" \
         "button in Mainsail/Fluidd's update manager to look now."
    [ "${ok}" = 1 ] || return 1
    echo "[OK] no problem found in the setup"
}

# --check: exit status 1 when a problem was found
if [ "${CHECK}" = 1 ]; then
    if check_updates; then exit 0; else exit 1; fi
fi

# the web panel: a failure (no nginx, another web server, no sudo) is a
# note, never a failed install - the plugin works without it
panel() {
    local site found=""
    for site in ${NGINX_SITE:-} /etc/nginx/sites-available/mainsail \
                /etc/nginx/sites-available/fluidd; do
        [ -n "${site}" ] && [ -f "${site}" ] && found=1 && break
    done
    if [ -z "${found}" ]; then
        [ "${1:-}" = "-u" ] && return 0
        echo "[NOTE] web panel not installed: no nginx site of Mainsail or" \
             "Fluidd found (NGINX_SITE=... web/install-panel.sh installs it" \
             "on another setup; --no-panel skips this)"
        return 0
    fi
    "${SRC_PATH}/web/install-panel.sh" "$@" || \
        echo "[WARN] web panel ${1:+removal }failed (see above); the plugin" \
             "itself is ${1:+un}installed. Retry: web/install-panel.sh $*"
}

[ "${FORCE}" = 1 ] || check_idle
if [ "${UNINSTALL}" = 1 ]; then
    check_foreign "${LINK}"
    rm -f "${LINK}"
    echo "[UNINSTALL] removed ${LINK}"
    [ "${MOONRAKER_REG}" = 1 ] && unregister_moonraker
    [ "${PANEL}" = 1 ] && panel -u
    echo "Next: remove [phase_correction] from printer.cfg, then restart" \
         "Klipper. Reports in <config dir>/phase_correction/ are kept."
    exit 0
fi

PIN=""; UNPIN=""
if [ -n "${VERSION}" ]; then checkout_version; else start_on_release; fi
check_foreign "${LINK}"
# a second copy in klippy/extras would shadow or clash with the plugin link
if [ "${DEST}" != "${KLIPPER_PATH}/klippy/extras" ]; then
    check_foreign "${KLIPPER_PATH}/klippy/extras/${PKG}"
fi
command -v gcc >/dev/null || { echo "[ERROR] gcc needed"; exit 1; }
PY=$( (curl -s --max-time 3 "${MOONRAKER}/printer/info" 2>/dev/null ||
       wget -qO- "${MOONRAKER}/printer/info" 2>/dev/null) | \
     python3 -c 'import sys,json;print(json.load(sys.stdin)["result"]["python_path"])' \
     2>/dev/null || true)
PY=${PY:-"${HOME}/klippy-env/bin/python"}
"${PY}" -c 'import numpy' 2>/dev/null || \
    echo "[WARN] numpy missing in ${PY}: PHASE_CORRECTION_CALIBRATE/VERIFY" \
         "need it -> $(dirname "${PY}")/pip install numpy"
matplotlib_check
ln -sfnT "${LINK_TARGET}" "${LINK}"
rm -f "${LINK_TARGET}"/phase_sk*.so* "${LINK_TARGET}"/phase_sk*.tmp
echo "[INSTALL] ${LINK} -> ${LINK_TARGET}"
[ "${MOONRAKER_REG}" = 1 ] && register_moonraker
[ "${MOONRAKER_REG}" = 1 ] && [ -n "${VERSION}" ] && set_pin
[ "${PANEL}" = 1 ] && panel
echo "Next: add [phase_correction] to printer.cfg (see docs/configuration.md)," \
     "then restart the Klipper service while nothing is printing:" \
     "sudo systemctl restart klipper (Mainsail: Service Control > Klipper)." \
     "A plain RESTART may not load the new plugin."
