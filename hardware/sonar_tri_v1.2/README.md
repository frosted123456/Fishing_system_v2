# Three-piece sonar board v1.2 (2026-11-29)

Status: **generated, not ordered, not built.** It is built on the pod board v1.0, which has also never been built, so every
"verify before ordering" item of the v1.0 README still applies. Board v1.1 is kept untouched in `sonar_tri_v1.1/`.

## What changed against v1.1

| # | Change | Where | Why |
|---|---|---|---|
| 1 | **47 ohm in series** on SCLK, SDI, TS_IO1 and TS_IO2 (R404 to R407, 0603) | strip, under the Pico, 2.6 mm from its pins | each of these lines runs 70 to 135 mm to three chips. By the usual rule that is right at the length where a series resistor is needed (feedback from Cauf61, checked in SonarPhaseMapping doc 31) |
| 2 | **Supply filter for the TUSS4470**: R63 4.7 ohm in series (0603, new), C14 1 uF -> 10 uF. New net TVDD | every piece | the chip runs its whole receiver from this pin (11.5 mA) and TI asks for a stable supply. The 3.3 V regulator is in power-save mode at this small load: its output steps by 33 mV. See "The supply filter" below |
| 3 | Labels: "SONAR POD v1.2" on each piece, "3-PUCK TEST STRIP v1.2" on the strip. The note "cut the tabs for pod use" moved up: it was printed across "PIECE A" | silkscreen | |

Everything else is the v1.1 copper: compared net by net, only the nets 3V3 and TVDD differ on a piece, and only the four
lines of change 1 on the strip.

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
| Netlist, one piece against `src/design.py` | 394 pads, 0 mismatches |
| Netlist, whole board (3 pieces + strip) | 1288 pads, 0 mismatches |
| Copper of a v1.2 piece against a v1.1 piece | only the nets 3V3 and TVDD changed; 4 tracks and 1 via more |
| Board file read a second time with a separate script (not KiCad) | R63 to the chip pin 16 mm, to C14 19 mm; series resistors 2 mm from the Pico pins; lines to the chips 70 to 135 mm |
| Pico land pattern against a widely used KiCad footprint (ncarandini RPi_Pico_SMD_TH) | same pitch, row spacing 17.78 mm, holes, pin 1 place and numbering. Not compared with the data sheet drawing itself |
| Pico pin functions | ADC0-2, UART0, I2C1 as used. SCLK = GP2 and SDI = GP3 are SPI0 pins, but the three SDO lines (GP10-12) are not SPI0 inputs: read them with PIO or in software |
| Ground across the tabs | inner layer 1 only: 15 webs of 0.5 mm per piece (7.4 mm of copper), one web above every line |
| New part numbers on JLC's pages (29 Nov) | C23182 47 ohm 0603, C23164 4.7 ohm 0603, C19702 10 uF 10 V X5R 0603: all "Basic" |
| Left in the DRC report | same as v1.1, nothing new: silkscreen overlaps (57, one fewer), library warnings (199), courtyard overlaps (39: 13 per piece, the 0402 parts sit inside the old 0603 outlines on purpose), 11 thermal reliefs with one spoke (still connected) |

Nothing was simulated electrically and nothing was measured.

## Who solders what

| Part | Where | By |
|---|---|---|
| All small parts, TUSS4470, supplies, ADS7042, USB-C, U.FL socket J6, transformer-stage small parts, R401-R407 on the strip | every piece | JLCPCB (310 parts, 54 BOM lines, one build) |
| ESP32-S3-WROOM-1U (U4) | back of a piece | hand, pods only |
| LoRa module Ra-01SH (U5) | top of a piece | hand, hubs only |
| Transformer T1 and link R51 | top of a piece | hand, only for the ~200 V test |
| Plugs J1-J4 | every piece | hand |
| Pico / Pico W (U401) on two 1 x 20 pin headers, headers J403 (motion sensor), J404 (GPS) | strip | hand, 3-puck test only |

Every piece leaves JLCPCB as **DIRECT drive** (20 V, or 33 V from the firmware).

**The Pico goes on pin headers soldered on both sides, not flat.** The footprint has the castellated pads, but in the
middle of the strip the USB plug would hit the board if the Pico sat flat (the plug body is thicker than the gap).
Flat mounting needs the Pico's USB end at a board edge: that is a different strip layout, not done here.

R404 to R407 sit under the Pico, between its two pin rows. Solder the pin headers after JLC's parts are on; the nearest
resistor pad is 1.3 mm from a header's solder pad.

## The supply filter (change 2)

| Item | Value |
|---|---|
| Regulator output (R2 100k, R3 18k) | 3.28 V; in power-save mode it moves between +2.5 % and +3.5 % (TI data sheet), so 33 mV steps |
| When is it in power-save mode | below about 100 mA of load (TI data sheet). A piece without ESP32 draws about 13 mA on 3.3 V (est.); with an ESP32 that is not transmitting it stays under 100 mA too (est.) |
| TUSS4470 current on this pin | 11.5 mA typical, 7 to 13 mA (data sheet) |
| Drop across R63 | 54 mV typical, 61 mV at most |
| Voltage at the chip | 3.22 V typical; 3.13 V with every tolerance against it (the chip needs 3.1 V) |
| Filter corner | about 5 kHz (10 uF is about 7 uF at 3.3 V) |
| At 200 kHz | 32 dB less ripple than without |
| Also behind R63 | the NCS pull-up R34 and ADS7042 pin 1 (they hang on the same branch) |
| To go back to v1.1 behaviour | solder blob across R63 |

What it does not remove: the slow part of the steps, below 5 kHz. If the bench shows them in the envelope, load the 3.3 V
rail with more than 100 mA and the regulator switches at a fixed 2.4 MHz instead: a 22 to 27 ohm, 1 W resistor in the
empty J3 holes (pin 1 = 3.3 V, pin 2 = ground). That is for the bench, not for a battery pod.

Not done: bringing the regulator's mode pin (PS/SYNC, U2 pin 13) out to a bridge. It is tied to ground under the chip and
boxed in by the 5 V track on one side; freeing it means re-routing the regulator corner.

## Firmware rules for the Pico (3-puck test)

| Rule | Why |
|---|---|
| No SPI traffic while listening; read the envelopes with the Pico's own ADC (GP26 to GP28) | SCLK and SDI pass 4 mm from the receiver input at the chip |
| EN_B low (boost off) while listening | the converter is the loudest thing on a piece. The chip draws only 0.24 mA from VPWR, so the capacitors hold it: about 1 V lost in 20 ms (est.) |
| SDO of the three chips on GP10 to GP12: read with PIO, three lines at once | they are not hardware SPI inputs |
| First switch-on of the boosts: raise EN_B in short pulses | three converters without soft start begin together on one USB port (est.; not simulated for this board) |
| Pico's own regulator in fixed-frequency mode while sampling | the Pico's ADC reference comes from its 3.3 V |

## Changes to each piece (against v1.0)

| # | Change | Why |
|---|---|---|
| 1 | Transformer links are **solder bridges**: SJ42, SJ43, SJ46, SJ54 (their resistors R42, R43, R46, R54 are now fitted; R42 / R43 / R54 as 0402) and SJ48, SJ53, SJ59 (were 0 ohm parts) | conversion with an iron, no parts to find |
| 2 | R51 (transformer to transducer, +-110 V) stays a 1206 link | a bridge gap is too small for that voltage; reuse a removed R40 or R52 |
| 3 | CFLT C17 (now 0402) goes to GND through **R62 0 ohm 0402** | remove R62 = carrier passes to VOUT and the ADS7042 |
| 4 | **OUT3** (zero-cross output, TUSS4470 pin 1) wired to ESP32 **IO35** (module pad 28) and to the tab | the phase signal. IO35 is free on the N4 / N8 / N16 / N8R2 modules only |
| 5 | Tab bus on inner layer 2 (In2), 12 lines to the top edge | reaches the strip; cut with the tab |
| 6 | 5 ground stitching vias removed at the top-left edge | they sat in the path of the tab lines |
| 7 | v1.2: R63 and C14 10 uF, net TVDD (see above) | TUSS4470 supply filter |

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
| 4 | TS_IO2 (burst) | yes | GP5 through R407 |
| 5 | TS_IO1 (burst) | yes | GP4 through R406 |
| 6 | SDO (data out) | no | GP10 / GP11 / GP12 |
| 7 | SDI (data in) | yes | GP3 through R405 |
| 8 | SCLK | yes | GP2 through R404 |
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
| Pico land pattern (pad 1.6 x 3.2 mm, 0.8 mm outside the hole row, holes 1.0 mm) | now checked against a widely used footprint, still not against the data sheet drawing | compare with Figure 5 of the Pico W data sheet if the Pico is ever to be soldered flat |
| R63 lies at 45 degrees | JLC places it, but the preview is worth a look | check R163, R263, R363 in the JLC preview |
| Voltage at the TUSS4470 behind R63 | 3.13 V in the worst case, 0.03 V above the chip's minimum | measure pin 10 (or C13) on the first board; below 3.15 V, bridge R63 or fit 2.2 ohm |
| 3.3 V regulator in power-save mode | steps of 33 mV on the rail; R63 / C14 take 32 dB off at 200 kHz, the slow part stays | noise floor of a piece with and without a 25 ohm load on 3.3 V |
| R404 to R407 under the Pico | cannot be reached once the Pico is soldered | check the four lines with a meter before soldering the Pico |
| Pico W antenna | bus tracks pass about 3.5 mm under the antenna end; copper fill is kept away from it | Wi-Fi range will be reduced; not needed for USB logging |
| Rotations of the new parts in the JLC preview | not seen | check SJ-neighbour 0402 parts and R401-R403 |
| Pico firmware | does not exist | to be written (PIO capture of three zero-cross lines is on paper only) |
| Power in the 3-puck test | pieces are fed from the Pico's USB 5 V through each piece's diode D4 | do not plug piece batteries or a piece's own USB at the same time as a first test |

## For the next revision

Nothing in this section is in the v1.2 files.

| # | Change | From | How much | Notes |
|---|---|---|---|---|
| 1 | No 90 degree corners in the tracks: 45 degrees or rounded | feedback on the Open Echo Discord, 2026-11-30 | 49 corners per piece, 172 on the whole board (of 384 and 1,197 corners in open track). None is sharper than 90 degrees | Tidiness, not a fault: at 200 kHz and at this board's logic edges a corner has no measurable effect (Brooks 1998, measured; Bogatin 2021). They sit mostly on supplies and slow lines; three per piece are on the receiver inputs (INN, RIN1, AINP). Do it in the generator after routing, on the piece, then rebuild the whole board, refill the zones and run the DRC again. Same pass: the two joints per piece where a track doubles back onto a pad |

Still to decide (Frank) before a next revision is drawn:

| Question | Where it is discussed |
|---|---|
| SD card socket on the board, or stream over USB for now | SonarPhaseMapping doc 32, section 7 |
| Keep or drop the supply filter of change 2 | "The supply filter" above |
| Expansion header | not written up |

## Files

| File | Use |
|---|---|
| sonar_tri_v12.kicad_pcb / .kicad_pro / .kicad_dru | the whole board (KiCad 7 format, opens in KiCad 10) |
| sonar_tri_v12_gerbers.zip | JLC PCB order: 4 layers, 1.6 mm |
| assembly/sonar_tri_v12_bom_jlcpcb.csv, _cpl_jlcpcb.csv | JLC assembly upload |
| assembly/sonar_tri_v12_bom.xlsx | same in Excel, plus the list of parts JLC does not fit |
| piece/ | one piece alone: board, label-style schematic (.kicad_sch and PDF) |
| pics/ | the four conversion pictures |
| panel_f.png, panel_b.png | renders, front and back |
| audit/ | DRC reports |
| src/ | generator: `build_piece.sh` (v1.0 board -> piece; `eco_v12.py` is the supply filter), `build_panel.sh` (piece -> whole board, routing, files, pictures) |

On the printed board every piece carries the same names (R40, SJ42 ...). In the files the pieces are numbered +100, +200,
+300 (R140, R240, R340) and the strip is 4xx.
