#!/usr/bin/env bash
# Prune spare In2 rail stretches (hw/tools/prune_rails.py), trim supply stubs (hw/tools/trim_stubs.py), straighten the frozen routing in hw/routes.py
# (hw/tools/tidy_routes.py), rebuild the board and check it, then stitch fenced-in inner ground pockets
# (hw/tools/stitch_islands.py --inner) and freeze the result back into hw/routes.py.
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
finish() {        # pockets of inner-plane ground fenced in by rails and tracks get a via instead of being deleted
  "$KPY" hw/tools/stitch_islands.py hw/probepen_ai.kicad_pcb hw/probepen_ai.kicad_pcb --inner 2>&1 | grep -v Debug | tail -1
  "$KPY" hw/route.py --freeze 2>&1 | grep -v Debug | tail -1
  build
  exit 0
}

build
base=$(unconnected)
cp hw/routes.py "$W/routes.py"
"$KPY" hw/tools/tidy_extract.py >/dev/null 2>&1
# In2 rail stretches no via needs (loops, spare bars) and supply strips that run on past their last via
# split the planes for nothing: remove and trim them first
python3 hw/tools/prune_rails.py | tail -1
python3 hw/tools/trim_stubs.py | tail -1
cp hw/routes.py "$W/routes.py"
tidy; build; now=$(unconnected)
echo "unconnected before $base, after $now"
[ "$now" -le "$base" ] && finish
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
  finish
fi
cp "$W/routes.py" hw/routes.py; build
echo "tidy.sh: no single net explains the new unconnected items; hw/routes.py restored" >&2
exit 1
