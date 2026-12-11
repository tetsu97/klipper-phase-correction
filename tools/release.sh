#!/bin/bash
# Release a version (docs/releasing.md).  Run on an up-to-date, clean main,
# or on a branch release/X.Y (a fix for the stable release while main holds
# a beta); merge that branch into main afterwards, Moonraker offers only
# tags that are part of main.
#
#   tools/release.sh 0.13.0                 final release   (channel stable)
#   tools/release.sh 0.13.0-beta.1          pre-release     (channel beta)
#   tools/release.sh 0.13.0 --notes notes.md   GitHub release text from a
#                                          file (default: the CHANGELOG
#                                          section of this version)
#   tools/release.sh 0.13.0 --dry-run       checks and edits, no commit,
#                                          tag or push (git checkout . undoes)
#
# Steps: checks (branch, clean tree, in sync with the remote, tag unused,
# CHANGELOG has "## Unreleased" or "## <version>"), version bump
# (phase_correction/__init__.py; for final releases also the --version
# example in docs/installation.md and the issue template placeholder),
# CHANGELOG heading "## <version> (<date>)", tests (pyflakes, unit tests,
# panel script syntax, bash -n), commit "Release v<version>", annotated
# tag, push of main and the tag, GitHub release (gh; pre-release for
# -beta.N / -rc.N).
#
#   REMOTE=github   the remote to check and push (default: origin)
#   PY=python3      Python with numpy (and pyflakes) for the tests
#   TRAILER="..."   extra lines appended to the release commit message
set -eu
ROOT=$(cd "$(dirname "$0")/.." && pwd)
REMOTE=${REMOTE:-origin}
PY=${PY:-python3}
VER=""; NOTES=""; DRY=0
while [ $# -gt 0 ]; do
    case "$1" in
        --notes) NOTES=$2; shift ;;
        --dry-run) DRY=1 ;;
        -*) echo "unknown option $1"; exit 1 ;;
        *) VER=$1 ;;
    esac
    shift
done
die() { echo "[ERROR] $*"; exit 1; }
[ -n "$VER" ] || die "usage: tools/release.sh X.Y.Z[-beta.N|-rc.N] [--notes file] [--dry-run]"
echo "$VER" | grep -qE '^[0-9]+\.[0-9]+\.[0-9]+(-(beta|rc)\.[0-9]+)?$' ||
    die "version must look like 0.13.0, 0.13.0-beta.1 or 0.13.0-rc.1"
PRE=0; case "$VER" in *-*) PRE=1 ;; esac
TAG=v$VER
cd "$ROOT"
G() { git -C "$ROOT" "$@"; }

# --- checks
BRANCH=$(G rev-parse --abbrev-ref HEAD)
case "$BRANCH" in main|release/*) ;; *) die "not on main or release/X.Y" ;; esac
[ -z "$(G status --porcelain)" ] || die "uncommitted changes"
G fetch -q "$REMOTE" "$BRANCH" --tags
[ "$(G rev-parse HEAD)" = "$(G rev-parse "$REMOTE/$BRANCH")" ] ||
    die "$BRANCH differs from $REMOTE/$BRANCH (pull or push first)"
G rev-parse -q --verify "refs/tags/$TAG" >/dev/null && die "tag $TAG exists"
[ -z "$NOTES" ] || [ -f "$NOTES" ] || die "no notes file $NOTES"
grep -qE "^## (Unreleased|$VER)\b" CHANGELOG.md ||
    die "CHANGELOG.md has no '## Unreleased' or '## $VER' section"
command -v gh >/dev/null || [ $DRY = 1 ] || die "gh (GitHub CLI) needed"

# --- edits
DATE=$(date +%F)
"$PY" - "$VER" "$DATE" "$PRE" <<'PY'
import re, sys
ver, date, pre = sys.argv[1], sys.argv[2], sys.argv[3] == "1"
def edit(path, pattern, repl, required=True):
    s = open(path).read()
    n = re.subn(pattern, repl, s, count=1, flags=re.M)
    if n[1] == 0 and required:
        sys.exit("[ERROR] %s: pattern %r not found" % (path, pattern))
    open(path, "w").write(n[0])
edit("phase_correction/__init__.py", r'^VERSION = "[^"]*"', 'VERSION = "%s"' % ver)
s = open("CHANGELOG.md").read()
if not re.search(r"^## %s \(" % re.escape(ver), s, re.M):
    edit("CHANGELOG.md", r"^## (Unreleased|%s)[ \t]*$" % re.escape(ver),
         "## %s (%s)" % (ver, date))
if not pre:
    edit("docs/installation.md", r"--version v[0-9][^ ]*(\s+# that release)",
         r"--version v%s\1" % ver)
    edit(".github/ISSUE_TEMPLATE/test-report.yml",
         r"phase_correction [0-9][0-9.]*", "phase_correction %s" % ver, False)
PY

# --- tests
echo "== tests"
"$PY" -m pyflakes phase_correction tools tests || die "pyflakes"
"$PY" -m unittest discover -s tests -p 'test_*.py' -q 2>&1 | tail -3
"$PY" -m unittest discover -s tests -p 'test_*.py' -q >/dev/null 2>&1 ||
    die "unit tests"
if command -v node >/dev/null; then
    node -e '
const s = require("fs").readFileSync("web/index.html", "utf8");
for (const m of s.matchAll(/<script>([\s\S]*?)<\/script>/g)) new Function(m[1]);
' || die "panel script syntax"
fi
for f in install.sh web/install-panel.sh tests/*.sh tools/*.sh; do
    bash -n "$f" || die "bash -n $f"
done

# --- release notes: the CHANGELOG section of this version
NOTES_FILE=$(mktemp)
if [ -n "$NOTES" ]; then
    cp "$NOTES" "$NOTES_FILE"
else
    awk -v v="$VER" '
        $0 ~ "^## " v " " {on = 1; next}
        on && /^## / {exit}
        on {print}' CHANGELOG.md > "$NOTES_FILE"
    printf '\n**Update:** Moonraker'"'"'s update manager (Mainsail/Fluidd), then restart the Klipper service while the printer is idle (Mainsail: Power menu → Service Control → Klipper → Restart; a plain RESTART may not load the new code); reload the panel page (Ctrl+F5).\n\nFull list: [CHANGELOG.md](https://github.com/tetsu97/klipper-phase-correction/blob/main/CHANGELOG.md).\n' >> "$NOTES_FILE"
fi
[ -s "$NOTES_FILE" ] || die "empty release notes"
echo "== release notes"; cat "$NOTES_FILE"; echo "=="
G diff --stat

if [ $DRY = 1 ]; then
    echo "[DRY RUN] nothing committed; 'git -C $ROOT checkout .' undoes the edits"
    rm -f "$NOTES_FILE"; exit 0
fi

# --- commit, tag, push, GitHub release
G add -A phase_correction/__init__.py CHANGELOG.md docs/installation.md \
    .github/ISSUE_TEMPLATE/test-report.yml
G commit -q -m "Release $TAG${TRAILER:+

$TRAILER}"
G tag -a "$TAG" -m "$TAG"
G push -q "$REMOTE" "$BRANCH" "$TAG"
if [ $PRE = 1 ]; then
    gh release create "$TAG" --title "$TAG" --notes-file "$NOTES_FILE" --prerelease
else
    gh release create "$TAG" --title "$TAG" --notes-file "$NOTES_FILE" --latest
fi
rm -f "$NOTES_FILE"
[ "$BRANCH" = main ] || echo "[NEXT] merge $BRANCH into main and push it:" \
    "until then Moonraker does not offer $TAG"
echo "[RELEASED] $TAG ($([ $PRE = 1 ] && echo "beta channel" || echo "stable channel"))"
