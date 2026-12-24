# Audio PCBs

Two 2-layer boards that replace the breadboard wiring for the arm's audio
(two INMP441 I2S microphones and a MAX98357A I2S amplifier on the Jetson).

| Board | Size | Mounting | Notes |
|---|---|---|---|
| `arm-audio-board` | 64 × 48 mm | 4 × M3, 57 × 41 mm pattern | Headers for the Jetson I2S lines and the amp, plus shared 3V3 / 5V / GND / I2C rows |
| `arm-mic-board` | 50 × 30 mm | 2 × M3, 43 mm apart | Two INMP441 mics, 26 mm apart (left/right), cabled to the main board |

![Audio board](arm-audio-board/preview.png)
![Mic board](arm-mic-board/preview.png)

- KiCad projects: open the `.kicad_pro` in each folder (made in KiCad 7, opens in KiCad 8/9).
- Fabrication files: `gerbers/*.zip`, ready to upload to JLCPCB or similar. Ordered from JLCPCB (5 of each), December 2026.
- The capacitors on the boards are optional through-hole decoupling caps. Check polarity marks before soldering (square pad = pin 1 / +).
- All parts are through-hole headers; the modules plug in rather than being soldered to the board.

## How the boards were made

The boards were generated from Python rather than drawn by hand:

| Script | Job |
|---|---|
| `scripts/gen_sch.py` | Builds the schematics |
| `scripts/gen_pcb.py` | Places the footprints and board outline |
| `scripts/route.py` | Simple 2-layer A* grid router (0.25 mm grid, 0.4 mm tracks, 0.25 mm clearance) |
| `scripts/finish.py` | Adds ground pours on both layers and runs DRC |
| `scripts/render.sh` | Renders the preview images |

Both boards pass KiCad DRC with 0 errors and 0 unconnected nets.
