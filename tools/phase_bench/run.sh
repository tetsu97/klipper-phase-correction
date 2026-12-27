#!/bin/bash
# Run offline on either a new corpus or an existing private baseline.
set -euo pipefail
umask 077
here=$(cd "$(dirname "$0")" && pwd)
if [[ $# -lt 3 || $# -gt 4 ]]; then
    echo "Usage: $0 CORPUS OUTPUT_DIR BASELINE [--record]" >&2
    exit 2
fi
python_bin=${PYTHON:-python3}
mkdir -p "$2"
for task in tails grids; do
    for source in public panel machine; do
        "$python_bin" "$here/bench.py" "$task" "$1" "$2/$task-$source.json" \
            --source "$source" --jobs "${JOBS:-4}"
    done
done
"$python_bin" "$here/regress.py" "$1" "$2" "$3" "${@:4}"
