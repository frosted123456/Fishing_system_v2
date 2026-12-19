#!/bin/bash
# piece v1.2 from the routed v1.0 board: v1.1 changes -> v1.2 change (TUSS4470 supply filter) -> texts -> silk -> fill -> DRC -> netlist check
set -e; cd "$(dirname "$0")/.."
cp src/template.kicad_pro work/piece.kicad_pro; cp src/template.kicad_dru work/piece.kicad_dru
python3 src/eco_piece.py work/base.kicad_pcb work/piece.kicad_pcb 2>&1 | grep -v swig | tail -13
python3 src/eco_v12.py work/piece.kicad_pcb work/piece.kicad_pcb 2>&1 | grep -v swig | tail -2
python3 src/post_piece.py work/piece.kicad_pcb work/piece.kicad_pcb 2>&1 | grep -v swig
python3 src/silk.py work/piece.kicad_pcb work/piece.kicad_pcb 2>&1 | grep -v swig
python3 src/fill.py work/piece.kicad_pcb >/dev/null 2>&1
python3 src/drc.py work/piece.kicad_pcb work/drc_piece.txt 2>&1 | grep -v swig
python3 src/netcheck.py work/piece.kicad_pcb 2>&1 | grep -v swig | tail -3
