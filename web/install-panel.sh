#!/bin/bash
# Serve the phase correction web panel next to Mainsail/Fluidd and add a
# "Phase correction" item to the Mainsail sidebar (.theme/navi.json).
#
#   web/install-panel.sh            install (nginx location + sidebar item)
#   web/install-panel.sh -u         remove both
#
#   NGINX_SITE=/etc/nginx/sites-available/fluidd  the site file(s) to change
#                    (default: every Mainsail and Fluidd site found, so
#                    both ports serve the panel when both are installed)
#   CONFIG_DIR=~/printer_data/config               Klipper config directory
#   NO_NAVI=1                                      only the nginx part
#   WEBCAM=1         also add it as a Mainsail webcam (HTML iframe) so it
#                    can be shown inside the dashboard's webcam panel
#
# Each nginx site file is backed up next to itself before any change.
set -eu
WEB_PATH=$(cd "$(dirname "$0")" && pwd)
MOONRAKER=${MOONRAKER:-"http://localhost:7125"}
CONFIG_DIR=${CONFIG_DIR:-"${HOME}/printer_data/config"}
NAVI="${CONFIG_DIR}/.theme/navi.json"
# Under /server/: Mainsail's (and Fluidd's) PWA service worker answers every
# page navigation with its own index.html except the API paths, so on HTTPS
# (a reverse proxy with a domain) /phase-correction/ showed Mainsail. nginx
# serves this path itself (^~ beats the interface's /server regex location);
# Moonraker never sees it. The old path stays for plain-http bookmarks.
URL_PATH=/server/phase-correction/
LEGACY_PATH=/phase-correction/
NAME="Phase correction"
MARK="# phase_correction panel"
# mdi "sine-wave"
ICON="M16.5,21C13.5,21 12.31,16.76 11.05,12.28C10.14,9.04 9,5 7.5,5C4.11,5 4,11.93 4,12H2C2,11.63 2.06,3 7.5,3C10.5,3 11.71,7.25 12.97,11.74C13.83,14.8 15,19 16.5,19C19.94,19 20.03,12.07 20.03,12H22.03C22.03,12.37 21.97,21 16.5,21Z"

if [ "$EUID" -eq 0 ]; then
    echo "[ERROR] do not run as root (sudo is used where needed)"; exit 1
fi
SITES=()
for s in ${NGINX_SITE:-/etc/nginx/sites-available/mainsail /etc/nginx/sites-available/fluidd}; do
    [ -f "${s}" ] && SITES+=("${s}")
done
[ "${#SITES[@]}" -gt 0 ] || {
    echo "[ERROR] nginx site file not found, set NGINX_SITE=..."; exit 1; }

cam_uid() {
    curl -fsS "${MOONRAKER}/server/webcams/list" 2>/dev/null | python3 -c '
import json, sys
for c in json.load(sys.stdin)["result"]["webcams"]:
    if c.get("name") == sys.argv[1]:
        print(c.get("uid", "")); break' "${NAME}" 2>/dev/null || true
}

# add (1) or remove (0) the sidebar entry, keeping other entries
navi() {
    python3 - "${NAVI}" "$1" "${NAME}" "${URL_PATH}" "${ICON}" \
        "${LEGACY_PATH}" <<'EOF'
import json, os, sys
path, add, name, url, icon, legacy = sys.argv[1:]
items = []
if os.path.exists(path):
    with open(path) as f:
        items = json.load(f)
items = [i for i in items if i.get("href") not in (url, legacy)]
if add == "1":
    items.append({"title": name, "href": url, "target": "_self",
                  "icon": icon, "position": 25})
elif not items and os.path.exists(path):
    os.remove(path)
    sys.exit(0)
os.makedirs(os.path.dirname(path), exist_ok=True)
with open(path + ".tmp", "w") as f:
    json.dump(items, f, indent=2)
os.replace(path + ".tmp", path)
EOF
}

# reload_nginx SITE BACKUP: restore the backup if the new config fails
reload_nginx() {
    if sudo nginx -t 2>/dev/null; then
        sudo systemctl reload nginx
    else
        echo "[ERROR] nginx config test failed, restoring backup of $1"
        sudo cp "$2" "$1"
        sudo nginx -t
        exit 1
    fi
}

remove_cam() {
    local u
    u=$(cam_uid)
    if [ -n "${u}" ]; then
        curl -fsS -X DELETE "${MOONRAKER}/server/webcams/item?uid=${u}" \
            >/dev/null && echo "[REMOVE] webcam entry '${NAME}'"
    fi
}

if [ "${1:-}" = "-u" ]; then
    for SITE in "${SITES[@]}"; do
        grep -q "${MARK}" "${SITE}" || continue
        # delete only a complete block: a lone begin marker would make the
        # sed range run to the end of the file
        if ! awk -v b="${MARK} begin" -v e="${MARK} end" \
                'index($0, b) {o = 1} index($0, e) && o {ok = 1} END {exit !ok}' "${SITE}"; then
            echo "[ERROR] ${SITE}: '${MARK} begin' without a following" \
                 "'${MARK} end' - edit it by hand"; continue
        fi
        BAK="${SITE}.bak-phase-correction-$(date +%Y%m%d-%H%M%S)"
        sudo cp "${SITE}" "${BAK}"
        sudo sed -i "/${MARK} begin/,/${MARK} end/d" "${SITE}"
        reload_nginx "${SITE}" "${BAK}"
        echo "[UNINSTALL] nginx location removed from ${SITE} (backup ${BAK})"
    done
    [ -f "${NAVI}" ] && navi 0 && echo "[UNINSTALL] sidebar item removed"
    remove_cam
    exit 0
fi

# nginx runs as www-data: the panel directory must be reachable
if ! sudo -u www-data test -r "${WEB_PATH}/index.html" 2>/dev/null; then
    echo "[WARN] nginx (www-data) cannot read ${WEB_PATH}/index.html;"
    echo "       check the permissions of the parent directories (chmod o+x)"
fi

for SITE in "${SITES[@]}"; do
if grep -qF "location ^~ ${URL_PATH}" "${SITE}" \
        && grep -qF "location = ${URL_PATH%/} " "${SITE}"; then
    echo "[OK] nginx location already present in ${SITE}"
    continue
fi
if grep -q "${MARK}" "${SITE}" && ! awk -v b="${MARK} begin" \
        -v e="${MARK} end" 'index($0, b) {o = 1} index($0, e) && o {ok = 1}
        END {exit !ok}' "${SITE}"; then
    echo "[ERROR] ${SITE}: '${MARK} begin' without a following" \
         "'${MARK} end' - edit it by hand"; continue
fi
BAK="${SITE}.bak-phase-correction-$(date +%Y%m%d-%H%M%S)"
sudo cp "${SITE}" "${BAK}"
TMP=$(mktemp)
python3 - "${SITE}" "${TMP}" "${WEB_PATH}" "${URL_PATH}" "${MARK}" \
    "${LEGACY_PATH}" <<'EOF'
import re, sys
site, out, web, url, mark, legacy = sys.argv[1:]
s = open(site).read()
web = web.rstrip("/")


def loc(path, prefix):
    return ("    location %s%s {\n"
            "        alias %s/;\n"
            "        index index.html;\n"
            "        add_header Cache-Control \"no-cache\";\n"
            "    }\n") % (prefix, path, web)


# without the trailing slash: to the panel (a relative Location, so a
# reverse proxy's https:// stays)
slash = ("    location = %s {\n"
         "        absolute_redirect off;\n"
         "        return 301 %s;\n"
         "    }\n") % (url.rstrip("/"), url)
end = "    %s end\n" % mark
i = s.find(end)
if i >= 0:
    # installed before: add what the existing block lacks
    add = "" if "location ^~ %s " % url in s else loc(url, "^~ ")
    if "location = %s " % url.rstrip("/") not in s:
        add += slash
    s = s[:i] + add + s[i:]
else:
    block = ("    %s begin\n" % mark + loc(url, "^~ ") + slash
             + loc(legacy, "") + end + "\n")
    m = re.search(r"^[ \t]*location\s+/\s*\{", s, re.M)
    if not m:
        sys.exit("no 'location / {' in " + site)
    s = s[:m.start()] + block + s[m.start():]
open(out, "w").write(s)
EOF
sudo cp "${TMP}" "${SITE}"
rm -f "${TMP}"
reload_nginx "${SITE}" "${BAK}"
echo "[INSTALL] nginx (${SITE}): ${URL_PATH} -> ${WEB_PATH} (backup ${BAK})"
done

if [ -z "${NO_NAVI:-}" ]; then
    navi 1
    echo "[INSTALL] Mainsail sidebar item '${NAME}' (${NAVI}); reload Mainsail"
fi

if [ -n "${WEBCAM:-}" ]; then
    # an entry from before points at the old path: replace it
    if [ -n "$(cam_uid)" ] && ! curl -fsS "${MOONRAKER}/server/webcams/list" \
            2>/dev/null | grep -qF "\"${URL_PATH}\""; then
        remove_cam
    fi
    if [ -n "$(cam_uid)" ]; then
        echo "[OK] webcam entry '${NAME}' already present"
    else
        curl -fsS -X POST "${MOONRAKER}/server/webcams/item" \
            -H "Content-Type: application/json" \
            -d "{\"name\": \"${NAME}\", \"service\": \"iframe\",
                 \"stream_url\": \"${URL_PATH}\", \"snapshot_url\": \"\",
                 \"aspect_ratio\": \"3:4\", \"location\": \"printer\",
                 \"enabled\": true}" >/dev/null \
            && echo "[INSTALL] webcam entry '${NAME}' (HTML iframe)"
    fi
fi
echo "[DONE] Mainsail sidebar > ${NAME}, or http://<printer>${URL_PATH}" \
     "(Fluidd has no custom sidebar items: open the address or bookmark it)"
