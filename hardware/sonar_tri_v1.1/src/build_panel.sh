#!/bin/bash
# three-piece board: panel -> strip routing -> DRC -> order files -> pictures -> renders
set -e; cd "$(dirname "$0")/.."
for f in panel_u panel _pieceA _pieceB _pieceC; do cp work/panel_template.kicad_pro work/$f.kicad_pro; cp src/template.kicad_dru work/$f.kicad_dru; done
python3 src/panel.py work/piece.kicad_pcb work/panel_u.kicad_pcb 2>&1 | grep -v swig | tail -1
python3 src/route_strip2.py work/panel_u.kicad_pcb work/panel.kicad_pcb 2>&1 | grep -E "^failed|structured"
python3 src/drc.py work/panel.kicad_pcb work/drc_panel.txt 2>&1 | grep -v swig
mkdir -p out/assembly out/pics
python3 src/export_panel.py work/panel.kicad_pcb out/assembly 2>&1 | grep -v swig | tail -2
python3 src/convert_pics.py work/piece.kicad_pcb work/panel.kicad_pcb out/pics 2>&1 | grep -v swig | tail -1
python3 src/render.py work/panel.kicad_pcb out/panel 2>&1 | tail -1; rm -f out/*.svg
