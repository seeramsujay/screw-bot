#!/usr/bin/env bash
# Build the ToF-head boards end to end inside the spice-ai bake-off container (atopile 0.15.9, KiCad 10,
# freerouting), the recipe that scored best in the spice-ai bake-off:
#   gen_board.py -> ato build -> place.py -> freerouting -> final.py -> mksch.py -> DRC / ERC / Gerbers / BOM
#
#   hardware/tof_head/pcb/build.sh [base|head ...]      (default: both)
#
# Outputs land in hardware/tof_head/pcb/<board>/ : KiCad project (.kicad_pro/.kicad_sch/.kicad_pcb),
# gerbers/ + drill, BOM csv, drc.rpt / erc.rpt, placed.svg / routed.svg.
# Every step has a hard time limit; the container is named tofhead-pcb-<pid> and removed on exit.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
BOARDS="${*:-base head}"
NAME=tofhead-pcb-$$
cd "$HERE"
trap 'docker rm -f "$NAME" > /dev/null 2>&1 || true' EXIT     # only ever our own container
tar c gen_board.py boards.py place.py final.py mksch.py check_design.py | timeout 900 docker run -i --name "$NAME" --stop-timeout 5 \
  spice-ai-bakeoff:1 bash -c "
set -u
W=/tmp/tofw; mkdir -p \$W; cd \$W; mkdir gen; tar x -C gen
for b in $BOARDS; do
  P=tof_\$b; mkdir -p \$b/scratch; cd \$b
  { echo \"== \$b\"
    timeout 60 python3 -I ../gen/gen_board.py \$b . || exit 1
    timeout 180 ato --non-interactive build > scratch/ato.log 2>&1 || { grep -A8 'Code causing\|Errors' scratch/ato.log; exit 1; }
    timeout 60 python3 -I ../gen/place.py \$b layouts/default/default.kicad_pcb scratch/placed.kicad_pcb scratch/placed.dsn || exit 1
    timeout 60 kicad-cli pcb export svg --mode-single --fit-page-to-board --exclude-drawing-sheet -l F.Cu,B.Cu,F.SilkS,F.Fab,B.Fab,Edge.Cuts,F.CrtYd,B.CrtYd -o placed.svg scratch/placed.kicad_pcb > /dev/null
    timeout 300 /opt/freerouting/freerouting-cli -de scratch/placed.dsn -do scratch/routed.ses -mp 40 -l en > scratch/freerouting.log 2>&1
    grep -E 'Auto-routing stage completed|finished with state|unrouted' scratch/freerouting.log | tail -3
    timeout 60 python3 -I ../gen/final.py \$b scratch/placed.kicad_pcb scratch/routed.ses \$P.kicad_pcb || exit 1
    timeout 60 python3 -I ../gen/mksch.py . \$P > /dev/null || exit 1
    timeout 120 kicad-cli pcb drc --severity-all --schematic-parity --format report -o drc.rpt \$P.kicad_pcb | tail -1
    grep -E '^\[' drc.rpt | sed 's/:.*//' | sort | uniq -c || true
    grep -E 'Found [0-9]+' drc.rpt || true
    timeout 120 kicad-cli sch erc --severity-all --format report -o erc.rpt \$P.kicad_sch | tail -1
    grep -E '^\[' erc.rpt | sed 's/:.*//' | sort | uniq -c || true
    mkdir -p gerbers
    timeout 60 kicad-cli pcb export gerbers -o gerbers/ \$P.kicad_pcb > /dev/null
    timeout 60 kicad-cli pcb export drill -o gerbers/ \$P.kicad_pcb > /dev/null
    timeout 60 kicad-cli pcb export pos --side both --format csv --units mm -o \${P}_cpl.csv \$P.kicad_pcb > /dev/null
    for side in F B; do
      timeout 60 kicad-cli pcb export svg --mode-single --fit-page-to-board --exclude-drawing-sheet \
        -l \$side.Cu,\$side.SilkS,Edge.Cuts \$( [ \$side = B ] && echo --mirror ) -o routed_\$side.svg \$P.kicad_pcb > /dev/null
    done
    echo \"gerbers: \$(ls gerbers | wc -l) files\"
    timeout 60 python3 -I ../gen/check_design.py \$b \$P.kicad_pcb > design_check.txt 2>&1; tail -1 design_check.txt
  } 2>&1
  rm -rf layouts/default/build build .ato 2>/dev/null; cd ..
done
" 2>&1 | grep -v 'swig/python detected a memory leak'
for b in $BOARDS; do
  rm -rf "$HERE/$b"
  docker cp -q "$NAME:/tmp/tofw/$b" "$HERE/$b"
done
