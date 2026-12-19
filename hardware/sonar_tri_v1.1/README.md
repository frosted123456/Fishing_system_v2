# Three-piece sonar board v1.1 (2026-11-28)

Status: **generated, not ordered, not built.** It is built on the pod board v1.0, which has also never been built, so every
"verify before ordering" item of the v1.0 README still applies.

## What it is

One board, 178 x 85 mm, 4 layers, 1.6 mm: three identical sonar pieces (each = pod board v1.0 with the changes below,
58 x 53 mm) hanging from a 30 mm controller strip by perforated tabs.

| Use | How |
|---|---|
| 3-puck phase test | Board kept whole. A Pico / Pico W on the strip runs the three pieces. No ESP32 fitted. Power: the Pico's USB |
| Ice-fishing pods | Cut the tabs. Each piece is a pod board: solder its ESP32-S3 (back), plugs, and the LoRa module on a hub |

Pictures: `pics/convert_1_whole_board.png` (overview), `convert_2_transformer.png`, `convert_3_carrier.png`, `convert_4_pod.png`.

## Checks done

| Check | Result |
|---|---|
| Design-rule check, whole board | 0 unconnected, 0 clearance, 0 shorts, 0 hole or edge errors |
| Netlist, one piece against `src/design.py` | 392 pads, 0 mismatches |
| Netlist, whole board (3 pieces + strip) | 1274 pads, 0 mismatches |
| Left in the DRC report | silkscreen overlaps (58), library warnings (199), courtyard overlaps (39: 13 per piece, the 0402 parts sit inside the old 0603 outlines on purpose), 11 thermal reliefs with one spoke (still connected) |

Nothing was simulated electrically and nothing was measured.

## Who solders what

| Part | Where | By |
|---|---|---|
| All small parts, TUSS4470, supplies, ADS7042, USB-C, U.FL socket J6, transformer-stage small parts, R401-R403 on the strip | every piece | JLCPCB (303 parts, 51 BOM lines, one build) |
| ESP32-S3-WROOM-1U (U4) | back of a piece | hand, pods only |
| LoRa module Ra-01SH (U5) | top of a piece | hand, hubs only |
| Transformer T1 and link R51 | top of a piece | hand, only for the ~200 V test |
| Plugs J1-J4 | every piece | hand |
| Pico / Pico W (U401) on two 1 x 20 pin headers, headers J403 (motion sensor), J404 (GPS) | strip | hand, 3-puck test only |

Every piece leaves JLCPCB as **DIRECT drive** (20 V, or 33 V from the firmware).

**The Pico goes on pin headers soldered on both sides, not flat.** The footprint has the castellated pads, but in the
middle of the strip the USB plug would hit the board if the Pico sat flat (the plug body is thicker than the gap).
Flat mounting needs the Pico's USB end at a board edge: that is a different strip layout, not done here.

## Changes to each piece (against v1.0)

| # | Change | Why |
|---|---|---|
| 1 | Transformer links are **solder bridges**: SJ42, SJ43, SJ46, SJ54 (their resistors R42, R43, R46, R54 are now fitted; R42 / R43 / R54 as 0402) and SJ48, SJ53, SJ59 (were 0 ohm parts) | conversion with an iron, no parts to find |
| 2 | R51 (transformer to transducer, +-110 V) stays a 1206 link | a bridge gap is too small for that voltage; reuse a removed R40 or R52 |
| 3 | CFLT C17 (now 0402) goes to GND through **R62 0 ohm 0402** | remove R62 = carrier passes to VOUT and the ADS7042 |
| 4 | **OUT3** (zero-cross output, TUSS4470 pin 1) wired to ESP32 **IO35** (module pad 28) and to the tab | the phase signal. IO35 is free on the N4 / N8 / N16 / N8R2 modules only |
| 5 | Tab bus on inner layer 2 (In2), 12 lines to the top edge | reaches the strip; cut with the tab |
| 6 | 5 ground stitching vias removed at the top-left edge | they sat in the path of the tab lines |

Not done, and why: the "true carrier tap" (small amplifier on the transducer input). An echo is microvolts to
millivolts; the ADC step is 0.8 mV, so a useful tap needs about 60 dB of low-noise gain, which is a second receiver, not
a small add-on. The carrier option on this board is R62 only.

No series resistor at the TUSS4470 on OUT3: there is no room at pin 1. The line dives to In2 0.9 mm from the pin (ground
plane above it), and the 100 ohm resistors R401-R403 sit on the strip.

## Tab lines (per piece, left to right, x = 2.4 + 1.6 k mm from the piece's left edge)

| k | Line | Shared by the three pieces? | Pico pin |
|---|---|---|---|
| 0 | VOUT (envelope) | no | GP26 / GP27 / GP28 (A / B / C) |
| 1 | ADC_CS (ADS7042 chip select) | yes | GP9 |
| 2 | EN_B (boost on / off) | yes | GP0 |
| 3 | VDRV_EXT (33 V drive switch) | yes | GP1 |
| 4 | TS_IO2 (burst) | yes | GP5 |
| 5 | TS_IO1 (burst) | yes | GP4 |
| 6 | SDO (data out) | no | GP10 / GP11 / GP12 |
| 7 | SDI (data in) | yes | GP3 |
| 8 | SCLK | yes | GP2 |
| 9 | NCS (TUSS4470 chip select) | no | GP13 / GP14 / GP15 |
| 10 | OUT3 (zero-cross), through 100 ohm on the strip | no | GP6 / GP7 / GP8 |
| 11 | VBUS (5 V from the Pico's USB) | yes | VBUS |

Other Pico pins: GP16 = to GPS RX (UART0 TX), GP17 = from GPS TX (UART0 RX), GP18 / GP19 = motion sensor SDA / SCL (I2C1),
GP20 = GPS PPS, 3V3 OUT feeds both headers. GP21, GP22 free.

Each tab web carries one In2 line and ground on In1; the outer layers have no copper in the tabs.

## Conversions

| To | Do | Picture |
|---|---|---|
| Transformer drive (~200 V p-p) | remove R40, R41, R52, R56; close SJ42, SJ43, SJ46, SJ48, SJ53, SJ54, SJ59; put a removed 1206 link on R51; solder T1 | convert_2 |
| Back to direct | the reverse | convert_2 |
| Carrier to the ADC | remove R62 (blob to go back) | convert_3 |
| Pod board | cut both tabs of the piece, file flush, check with a meter that no two neighbouring tab lines touch; solder U4, plugs, U5 on a hub | convert_4 |

Never an ESP32 on a piece while the Pico strip is attached and in use: both would drive the same lines.

## Verify before ordering

| Item | Risk | Check |
|---|---|---|
| JLCPCB sees three boards plus a strip in one outline | may be priced as a panel with several designs, or queried | ask in the order remark / re-quote at 178 x 85 mm |
| Perforated tabs with traces between the holes (0.6 mm holes, 1.6 mm pitch, 1.0 mm webs) | JLC may ask to confirm; a web can tear a trace sideways when snapped | cut with flush cutters, do not snap; meter check afterwards |
| In2 is no longer a solid ground plane on the pieces (12 thin lines per piece, up to 45 mm long) | back-side tracks cross these gaps; In1 is still solid under the receiver | bench: noise floor of a piece |
| VBUS line is 0.3 mm on an inner layer (35 um / 2 = thin copper) | fine for a piece's average current; warm at a sustained 0.5 A (est.) | measure the piece current on the first board |
| OUT3 leaking into a receiver input | bends the phase | bench: phase of A with B and C zero-cross on, then off |
| VOUT and ADC_CS run side by side on In2 for ~25 mm | a few mV of clock on the envelope (est.) | scope VOUT at the Pico with the ADC clocked |
| 0402 parts R42, R43, R54, R62, C17 (C25077, C25741, C17168, C1536) | Basic / Extended status not checked | JLC parts page at order |
| Pico land pattern (pad 1.6 x 3.2 mm, 0.8 mm outside the hole row, holes 1.0 mm) | dimensions typed from the usual footprint, not read off the data sheet drawing | compare with Figure 5 of the Pico W data sheet |
| Pico W antenna | bus tracks pass about 3.5 mm under the antenna end; copper fill is kept away from it | Wi-Fi range will be reduced; not needed for USB logging |
| Rotations of the new parts in the JLC preview | not seen | check SJ-neighbour 0402 parts and R401-R403 |
| Pico firmware | does not exist | to be written (PIO capture of three zero-cross lines is on paper only) |
| Power in the 3-puck test | pieces are fed from the Pico's USB 5 V through each piece's diode D4 | do not plug piece batteries or a piece's own USB at the same time as a first test |

## Files

| File | Use |
|---|---|
| sonar_tri_v11.kicad_pcb / .kicad_pro / .kicad_dru | the whole board (KiCad 7 format, opens in KiCad 10) |
| sonar_tri_v11_gerbers.zip | JLC PCB order: 4 layers, 1.6 mm |
| assembly/sonar_tri_v11_bom_jlcpcb.csv, _cpl_jlcpcb.csv | JLC assembly upload |
| assembly/sonar_tri_v11_bom.xlsx | same in Excel, plus the list of parts JLC does not fit |
| piece/ | one piece alone: board, label-style schematic (.kicad_sch and PDF) |
| pics/ | the four conversion pictures |
| panel_f.png, panel_b.png | renders, front and back |
| audit/ | DRC reports |
| src/ | generator: `build_piece.sh` (v1.0 board -> piece), `build_panel.sh` (piece -> whole board, routing, files, pictures) |

On the printed board every piece carries the same names (R40, SJ42 ...). In the files the pieces are numbered +100, +200,
+300 (R140, R240, R340) and the strip is 4xx.
