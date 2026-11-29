#!/usr/bin/env bash
# Trim supply stubs (hw/tools/trim_stubs.py) and straighten the frozen routing in hw/routes.py
# (hw/tools/tidy_routes.py), rebuild the board and check it.
# Run it after every change to the routing: a router run, a touch-up, hand-drawn segments.
#   hw/tools/tidy.sh            (KICAD_PYTHON / KICAD_CLI as for the rest of hw/)
# If straightening leaves more unconnected items than before (a pour piece cut off), the changed net that
# does it is found by halving (a handful of rebuilds), written to hw/tidy_keep.txt as NET@LAYER and left as
# routed on that layer only.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../.." && pwd); cd "$ROOT"
KPY=${KICAD_PYTHON:-kicad-python}; KCLI=${KICAD_CLI:-kicad-cli}
W=$(mktemp -d)
build() { "$KPY" hw/gen_pcb.py >/dev/null 2>&1; "$KPY" hw/route.py >/dev/null 2>&1; }
unconnected() {
  "$KCLI" pcb drc --severity-all --format json --units mm -o "$W/drc.json" hw/probepen_ai.kicad_pcb >/dev/null 2>&1 || true
  python3 -c 'import json,sys; print(len(json.load(open(sys.argv[1]))["unconnected_items"]))' "$W/drc.json"
}
tidy() { python3 hw/tools/tidy_routes.py "$@" | tail -2; }

build
base=$(unconnected)
cp hw/routes.py "$W/routes.py"
"$KPY" hw/tools/tidy_extract.py >/dev/null 2>&1
# supply strips that run on past their last via are antennas that split the planes: trim them first
python3 hw/tools/trim_stubs.py | tail -1
cp hw/routes.py "$W/routes.py"
tidy; build; now=$(unconnected)
echo "unconnected before $base, after $now"
[ "$now" -le "$base" ] && exit 0
# one changed net cut a pour piece off: find it by halving the list of changed nets
read -r -a cand <<< "$(python3 -c 'import json; print(" ".join(dict.fromkeys(e["net"] + "@" + e["layer"] for e in json.load(open("hw/out/tidy_log.json")))))')"
try_skip() {      # held-back nets as arguments; true when the unconnected count is back to the start
  cp "$W/routes.py" hw/routes.py
  tidy --skip "$(IFS=,; echo "$*")" >/dev/null; build; now=$(unconnected)
  echo "holding back $*: unconnected $now"
  [ "$now" -le "$base" ]
}
while [ "${#cand[@]}" -gt 1 ]; do
  half=$(( ${#cand[@]} / 2 ))
  if try_skip "${cand[@]:0:half}"; then cand=("${cand[@]:0:half}"); else cand=("${cand[@]:half}"); fi
done
if try_skip "${cand[0]}"; then
  echo "${cand[0]}  # straightening it cut a pour piece off (hw/tools/tidy.sh, $(date +%F))" >> hw/tidy_keep.txt
  exit 0
fi
cp "$W/routes.py" hw/routes.py; build
echo "tidy.sh: no single net explains the new unconnected items; hw/routes.py restored" >&2
exit 1
