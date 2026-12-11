#!/bin/bash
# new installs start on their channel's newest release; others are not moved
set -u
SRC=$1; T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
export HOME=$T/home MOONRAKER=http://127.0.0.1:1 NO_RESTART=1 MOONRAKER_CONF=$T/moonraker.conf
export GIT_CONFIG_GLOBAL=$T/gitconfig; mkdir -p $HOME
git config --global user.name t; git config --global user.email t@t; git config --global init.defaultBranch main
git config --global --add safe.directory '*'
U=$T/up; mkdir $U; cp -r "$SRC"/install.sh "$SRC"/phase_correction "$SRC"/web $U/; rm -f $U/phase_correction/*.so
cd $U; git init -q; n=0
c() { n=$((n+1)); echo $n > n; git add -A; GIT_COMMITTER_DATE="2026-01-01T00:00:$(printf %02d $n)" git commit -qm "$1"; }
t() { GIT_COMMITTER_DATE="2026-01-01T00:00:$(printf %02d $n)" git tag -a "$1" -m "$1"; }
c a; t v0.15.1; c b; t v0.15.2; c c; t v0.16.0-beta.1; c d; t v0.16.0-beta.2; c e
fail=0
ck() { got=$(git -C $1 describe --tags); if [ "$got" = "$2" ] || { [ "$2" = main ] && [ "$(git -C $1 rev-parse HEAD)" = "$(git -C $U rev-parse HEAD)" ]; }; then echo "ok   $3: $got"; else echo "FAIL $3: $got, want $2"; fail=1; fi; }
fresh() { rm -rf $HOME/pc $HOME/klipper; mkdir -p $HOME/klipper/klippy/extras; touch $HOME/klipper/klippy/klippy.py; echo "[update_manager]" > $MOONRAKER_CONF; git clone -q $U $HOME/pc; }
run() { $HOME/pc/install.sh --force --no-panel --no-matplotlib "$@" > $T/log 2>&1 || { echo "exit $?"; tail -3 $T/log; }; }
fresh; run; ck $HOME/pc v0.15.2 "new, default"; grep -q "channel: stable" $MOONRAKER_CONF || echo FAIL channel; [ -L $HOME/klipper/klippy/extras/phase_correction ] || echo FAIL link
[ "$(git -C $HOME/pc rev-parse --abbrev-ref HEAD)" = main ] || echo FAIL branch
git -C $HOME/pc pull -q --ff-only origin main; run; ck $HOME/pc main "run again on main: not moved"
fresh; run --channel beta; ck $HOME/pc v0.16.0-beta.2 "new, beta"
fresh; run --channel dev; ck $HOME/pc main "new, dev"
fresh; run --version v0.15.1; ck $HOME/pc v0.15.1 "new, --version"
fresh; run --no-moonraker; ck $HOME/pc v0.15.2 "new, no moonraker"
fresh; echo "# x" >> $HOME/pc/install.sh; run; ck $HOME/pc main "new, local changes"; grep -h NOTE $T/log | head -1
fresh; printf '[update_manager phase_correction]\n' >> $MOONRAKER_CONF; run; ck $HOME/pc main "entry exists (klipper reinstalled)"
fresh; git -C $HOME/pc checkout -qb work; run; ck $HOME/pc main "other branch"
exit $fail
