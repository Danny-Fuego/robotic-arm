#!/bin/bash
n=$1
kicad-cli pcb export svg --layers F.Cu,B.Cu,F.Silkscreen,Edge.Cuts,F.Fab --page-size-mode 2 --exclude-drawing-sheet -o /tmp/$n.svg $n/$n.kicad_pcb >/dev/null 2>&1
python3 -c "import cairosvg" 2>/dev/null || pip install -q --break-system-packages cairosvg
python3 -c "import cairosvg;cairosvg.svg2png(url='/tmp/$n.svg',write_to='/tmp/$n-pcb.png',output_width=1400,background_color='white')"
