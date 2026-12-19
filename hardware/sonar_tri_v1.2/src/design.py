"""Sonar pod board v0.6 (see the v0.6 block at the end) - single source of truth (parts, pins, nets, placement).

v0.5 = v0.4 circuit + three things, on a smaller board (54 x 50 mm vs 74 x 56):
  1. Optional TRANSFORMER DRIVE (all DNP): TUSS4470 pre-driver mode -> 2 x 100 V N-FETs -> center-tapped transformer on a
     6-pin port (P1, 2.54 mm) -> transducer. Direct drive stays the default through two 0R links (R40/R41).
     Receive protection for the transformer mode: series 1206 resistor (R8B) + BAV99 clamp (D7) before CINP.
  2. Optional ADS7042 12-bit 1 MSPS ADC on the sonar envelope (DNP): shares SCLK/SDO with the TUSS4470 (both tri-state
     their SDO when deselected - checked in both datasheets), own CS on IO3. Gets around the S3 ADC 83 kHz limit.
  3. Ra-01SH LoRa moved to the BOTTOM side under the ESP32 module (hand-soldered, like the ESP32 module itself).
Layer stack, ground strategy, filters at the ADC pins, compact switcher loops: unchanged from v0.4 (see its README).
Module: ESP32-S3-WROOM-1U-N8 / N4 / N16 / N8R2 (hand-soldered). NOT the octal-PSRAM R8/R16V variants (IO47/48 used here
are free on those, but the pin budget assumes quad or no PSRAM).
Coordinates: mm, origin top-left, Y down (KiCad).
"""
P = {}
def part(ref, value, fp, pins, pos, rot=0, lcsc="", desc="", dnp=False, hand=False, variant=None, fixed=False, side="F"):
    P[ref] = dict(value=value, fp=fp, pins=pins, pos=pos, rot=rot, side=side, lcsc=lcsc, desc=desc, dnp=dnp,
                  handsolder=hand, variant=variant, fixed=fixed)

BOARD_NAME = "sonar_pod_v05"
BOARD_W, BOARD_H = 54.0, 50.0
R06 = "Resistor_SMD:R_0603_1608Metric"; C06 = "Capacitor_SMD:C_0603_1608Metric"
C08 = "Capacitor_SMD:C_0805_2012Metric"; C12 = "Capacitor_SMD:C_1206_3216Metric"
R08 = "Resistor_SMD:R_0805_2012Metric"; R12 = "Resistor_SMD:R_1206_3216Metric"
SOD = "Diode_SMD:D_SOD-123"; IND = "Inductor_SMD:L_Sunlord_SWPA4020S"; TP = "TestPoint:TestPoint_Pad_1.0x1.0mm"
SOT = "Package_TO_SOT_SMD:SOT-23"
RLC = {"100k": "C25803", "10k": "C25804", "18k": "C25810", "200k": "C25811", "5.1k": "C23186", "10R": "C22859",
       "200R": "C8218", "1k": "C21190", "2.2k": "C4190", "100R": "C22775", "0R": "C21189"}
def R(ref, val, a, b, pos, rot=0, desc="", **kw):
    part(ref, val, R06, {1: a, 2: b}, pos, rot, RLC[val], desc, **kw)
def C(ref, val, a, b, pos, rot=0, desc="", **kw):
    fp, lc = {"100nF": (C06, "C14663"), "10nF": (C06, "C57112"), "1uF": (C06, "C15849"), "330pF": (C06, "C1664"),
              "22nF": (C06, "C21122"), "3.3nF": (C06, "C1613"), "1nF": (C06, "C1588"), "10uF 25V": (C08, "C15850"),
              "22uF 25V": (C08, "C45783"), "10uF 50V": (C12, "C13585"), "2.2uF 50V": (C12, "C50254")}[val]
    v = {"100nF": "100nF 50V", "330pF": "330pF C0G"}.get(val, val)
    part(ref, v, fp, {1: a, 2: b}, pos, rot, lc, desc, **kw)

# ======================= ESP32-S3-WROOM-1U, rot 180 (U.FL at the bottom; pins 1-14 on the RIGHT) =======================
part("U4", "ESP32-S3-WROOM-1U", "RF_Module:ESP32-S3-WROOM-1U",
     {1: "GND", 2: "3V3", 3: "EN",
      4: "VPWR_ADC",  # IO4  ADC1_CH3
      5: "NTC_ADC",   # IO5  ADC1_CH4
      6: "VOUT",      # IO6  ADC1_CH5 sonar envelope
      7: "TS_IO2",    # IO7  TUSS IO2 (burst)
      8: "TS_IO1",    # IO15 TUSS IO1
      9: "SDO",       # IO16 MISO (TUSS + ADS7042)
      10: "SDI",      # IO17 MOSI
      11: "SCLK",     # IO18 (TUSS + ADS7042)
      12: "NCS",      # IO8  TUSS CS
      13: "USB_DN", 14: "USB_DP",
      15: "ADC_CS",   # IO3  ADS7042 CS (strap only matters with a JTAG eFuse)
      16: "OUT4_R",   # IO46 TUSS OUT4 via R30 (input only)
      17: "BTN",      # IO9  RTC: wake
      18: "EXP1",     # IO10 test pad
      19: "EXP2",     # IO11 test pad
      20: "EN_B",     # IO12 boost enable
      21: "LORA_DIO1", 22: "LORA_TXEN", 23: "LORA_RST",   # IO13 / IO14 / IO21
      27: "IO0",
      31: "LORA_NSS", 32: "LORA_MOSI", 33: "LORA_MISO", 34: "LORA_SCK", 35: "LORA_RXEN", 36: "LORA_BUSY",  # IO38-42, IO44
      37: "LED",      # IO43 (U0TXD: blinks during the boot log - harmless)
      38: "HALL",     # IO2  RTC: wake
      39: "VBAT_ADC", # IO1  ADC1_CH0
      40: "GND", 41: "GND"},
     (12.2, 13.0), 180, "C2980297",
     "ESP32-S3-WROOM-1U-N8 (LCSC C2980297, JLC 'Standard Only'): HAND-SOLDERED. N4/N16/N8R2 also fit.", hand=True, fixed=True)
C("C30", "10uF 25V", "3V3", "GND", (26.6, 21.4), 0, "ESP32 bulk")
C("C31", "100nF", "3V3", "GND", (23.8, 20.9), 0)
R("R20", "10k", "3V3", "EN", (26.4, 19.5), 0, "EN pull-up")
C("C32", "1uF", "EN", "GND", (23.8, 19.4), 0, "EN delay")
R("R21", "10k", "3V3", "IO0", (8.0, 25.2), 0, "IO0 pull-up")
part("TP1", "BOOT", TP, {1: "IO0"}, (3.2, 25.0), desc="short to TP2 at power-up = download mode")
part("TP2", "GND", TP, {1: "GND"}, (5.4, 25.0))
R("R22", "2.2k", "LED", "LED_A", (11.0, 25.2), 0)
part("D6", "red", "LED_SMD:LED_0603_1608Metric", {1: "GND", 2: "LED_A"}, (13.6, 25.2), 0, "C2286", "status LED")
part("TP7", "IO10", TP, {1: "EXP1"}, (16.2, 25.0), desc="spare GPIO")
part("TP8", "IO11", TP, {1: "EXP2"}, (18.4, 25.0), desc="spare GPIO")
# filters AT the ESP32 pins
R("R11", "1k", "VOUT_I", "VOUT", (26.3, 14.6), 0, "anti-alias 1k + 3.3 nF")
C("C21", "3.3nF", "VOUT", "GND", (23.8, 15.2), 0)
R("R10", "10k", "3V3", "NTC_ADC", (26.3, 16.6), 0, "NTC pull-up")
C("C20", "100nF", "NTC_ADC", "GND", (23.8, 16.6), 0)
R("R15", "10k", "VPWR_ADC", "GND", (23.8, 18.0), 0)
C("C23", "100nF", "VPWR_ADC", "GND", (26.3, 18.0), 0)
R("R14", "100k", "VBOOST", "VPWR_ADC", (27.6, 11.5), 270, "VPWR x 10/110")
R("R12", "100k", "VB", "VBAT_ADC", (6.0, 28.0), 90, "VBAT/2")
R("R13", "100k", "VBAT_ADC", "GND", (8.0, 28.0), 90)
C("C22", "100nF", "VBAT_ADC", "GND", (10.0, 28.0), 90)
R("R16", "10k", "3V3", "HALL", (12.0, 28.0), 90, "Hall pull-up")
C("C24", "1nF", "HALL", "GND", (14.0, 28.0), 90)
R("R30", "1k", "OUT4", "OUT4_R", (30.6, 12.6), 0, "OUT4 series (IO46 is a strap pin)")

# ======================= USB-C (top edge) ==============================================================================
part("J5", "USB-C", "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
     {"A1": "GND", "B12": "GND", "A12": "GND", "B1": "GND", "S1": "GND", "A4": "VBUS", "B9": "VBUS", "A9": "VBUS", "B4": "VBUS",
      "A5": "CC1", "B5": "CC2", "A6": "USB_DP", "B6": "USB_DP", "A7": "USB_DN", "B7": "USB_DN"},
     (28.2, 3.4), 180, "C165948", "USB-C 16P", fixed=True)
R("R23", "5.1k", "CC1", "GND", (35.2, 5.4), 90, "CC pull-down")
R("R24", "5.1k", "CC2", "GND", (35.2, 8.2), 90)
part("D4", "B5819W", SOD, {1: "VB", 2: "VBUS"}, (36.6, 1.8), 0, "C8598", "USB OR diode (K=VB)")

# ======================= LoRa Ra-01SH on the BOTTOM, under the ESP32 (hand-soldered) ===================================
part("U5", "Ra-01SH", "RF_Module:Ai-Thinker-Ra-01-LoRa",
     {1: "LORA_ANT", 2: "GND", 3: "3V3", 4: "LORA_RST", 5: "LORA_TXEN", 6: "LORA_DIO1", 9: "GND", 10: "LORA_BUSY",
      11: "LORA_RXEN", 12: "LORA_SCK", 13: "LORA_MISO", 14: "LORA_MOSI", 15: "LORA_NSS", 16: "GND"},
     (15.2, 13.0), 0, "C2764087", "SX1262 915 MHz, BOTTOM side, hand-soldered (module IPEX, or J6)", hand=True,
     variant="lora", fixed=True, side="B")
C("C36", "10uF 25V", "3V3", "GND", (7.4, 24.4), 0, "LoRa bulk (bottom)", side="B", hand=True, variant="lora")
C("C37", "100nF", "3V3", "GND", (11.4, 24.4), 0, side="B", hand=True, variant="lora")
R("R29", "10k", "3V3", "LORA_NSS", (14.8, 24.4), 0, "NSS pull-up", side="B", hand=True, variant="lora")
part("J6", "DNP U.FL", "Connector_Coaxial:U.FL_Hirose_U.FL-R-SMT-1_Vertical", {1: "LORA_ANT", 2: "GND"}, (27.0, 4.6), 0,
     "C88374", "spare LoRa antenna connector (bottom)", dnp=True, variant="lora", side="B")

# ======================= TUSS4470 sonar front end ======================================================================
part("U1", "TUSS4470TRTJR", "Package_DFN_QFN:QFN-20-1EP_4x4mm_P0.5mm_EP2.5x2.5mm",
     {1: "", 2: "GND", 3: "NCS", 4: "SCLK", 5: "SDI", 6: "SDO", 7: "TS_IO1", 8: "TS_IO2", 9: "VOUT_I", 10: "3V3", 11: "INN",
      12: "INP", 13: "SGND", 14: "GND", 15: "OUTA", 16: "OUTB", 17: "VDRV", 18: "FLT", 19: "OUT4", 20: "VPWR", 21: "GND"},
     (33.5, 18.5), 0, "C1855776", "ultrasonic driver + log-amp receiver", fixed=True)
part("R7", "10R", R08, {1: "VBOOST", 2: "VPWR"}, (29.4, 14.5), 270, "C17415", "RPWR")
C("C11", "100nF", "VPWR", "GND", (31.1, 14.5), 90, "CPWR1 at pin 20")
C("C12", "2.2uF 50V", "VDRV", "GND", (35.6, 13.4), 90, "VDRV storage at pin 17")
C("C17", "3.3nF", "FLT", "SGND", (33.5, 13.9), 90, "CFLT 200 kHz")
C("C13", "10nF", "3V3", "GND", (35.3, 22.1), 270, "CVDD at pin 10")
C("C14", "1uF", "3V3", "GND", (35.5, 25.1), 270, "VDD bulk")
# direct drive (default): OUTA/OUTB -> transducer through 0R links. Transformer mode: remove R40/R41, fit the DNP parts.
R("R40", "0R", "OUTA", "XA", (38.2, 16.4), 0, "direct drive link A (remove for transformer mode)")
R("R41", "0R", "OUTB", "XB", (37.0, 14.6), 0, "direct drive link B (remove for transformer mode)")
# receive path: XA -> R8B (1206, 0R; 1k-2.2k in transformer mode) -> R8 200R -> C15 330 pF -> INP; D7 clamp (transformer mode)
part("R8B", "0R", R12, {1: "XA", 2: "RIN1"}, (41.8, 18.6), 90, "C17888", "RX series: 0R direct; 1k-2.2k 1206 with the transformer")
R("R8", "200R", "RIN1", "RINP", (39.6, 18.0), 270, "RINP")
C("C15", "330pF", "RINP", "INP", (38.7, 19.6), 180, "CINP")
part("D7", "DNP BAV99", SOT, {1: "GND", 2: "GND", 3: "RINP"}, (41.6, 22.0), 0, "C2500",
     "RX clamp +-0.7 V (fit with the transformer)", dnp=True)
C("C16", "22nF", "INN", "SGND", (38.3, 21.3), 0, "CINN 200 kHz")
part("FB1", "600R@100MHz", "Inductor_SMD:L_0805_2012Metric", {1: "SGND", 2: "GND"}, (38.6, 23.4), 0, "C1017", "SGND-GND")
part("R9", "DNP 0R", R06, {1: "SGND", 2: "GND"}, (38.6, 25.2), 0, desc="alternative to FB1", dnp=True)
part("D3", "DNP SMF24CA", "Diode_SMD:D_SMF", {1: "XA", 2: "XB"}, (44.6, 24.8), 90, desc="optional TVS (direct drive only)", dnp=True)
part("C43", "DNP tune", C12, {1: "XA", 2: "XB"}, (44.6, 19.0), 90, desc="tuning cap across the transducer (C0G, >=500 V in transformer mode)", dnp=True)
part("L3", "DNP 420uH", IND, {1: "XA", 2: "XB"}, (45.2, 29.8), 0, desc="shunt tuning inductor ~420 uH for 1500 pF @ 200 kHz (direct drive)", dnp=True)
part("J2", "XDCR", "Connector_JST:JST_XH_B5B-XH-A_1x05_P2.50mm_Vertical", {1: "XA", 2: "XB", 3: "SGND", 4: "NTC_ADC", 5: "GND"},
     (49.8, 26.0), 90, "", "transducer A, B, shield; NTC, NTC gnd (pin 1 at the bottom)", hand=True, fixed=True)
part("TP3", "VOUT", TP, {1: "VOUT_I"}, (28.6, 26.6), desc="scope: sonar envelope")

# ---- transformer drive (all DNP) ----
part("Q1", "DNP AP1002", SOT, {1: "GA", 2: "GND", 3: "DA"}, (41.2, 3.0), 0, "C2995324", "100 V 2 A N-FET (G=1 S=2 D=3)", dnp=True)
part("Q2", "DNP AP1002", SOT, {1: "GB", 2: "GND", 3: "DB"}, (41.2, 6.8), 0, "C2995324", "100 V 2 A N-FET", dnp=True)
part("R42", "DNP 10R", R06, {1: "OUTA", 2: "GA"}, (38.6, 3.4), 0, desc="gate R A", dnp=True)
part("R43", "DNP 10R", R06, {1: "OUTB", 2: "GB"}, (38.6, 6.4), 0, desc="gate R B", dnp=True)
part("R44", "DNP 10k", R06, {1: "GA", 2: "GND"}, (39.0, 1.6), 0, desc="gate pull-down A", dnp=True)
part("R45", "DNP 10k", R06, {1: "GB", 2: "GND"}, (38.6, 8.2), 0, desc="gate pull-down B", dnp=True)
part("P1", "XFMR PORT", "Connector_PinHeader_2.54mm:PinHeader_2x03_P2.54mm_Vertical",
     {1: "DA", 2: "DB", 3: "VTX", 4: "GND", 5: "XA", 6: "XB"}, (45.2, 2.2), 0, "",
     "transformer port: 1 drain A, 2 drain B, 3 center tap, 4 GND, 5/6 secondary (TDK B78416A2386A003 1:1:9 or toroid)",
     hand=True, fixed=True)
part("R46", "DNP 0R", R08, {1: "VBOOST", 2: "VTX"}, (52.0, 10.6), 90, desc="center tap from 24 V boost", dnp=True)
part("R47", "DNP 0R", R08, {1: "VB", 2: "VTX"}, (49.4, 10.8), 90, desc="center tap from battery (lower power)", dnp=True)
part("R48", "DNP 0R", R06, {1: "XB", 2: "GND"}, (47.0, 15.4), 0, desc="ground the secondary low side (transformer mode)", dnp=True)
part("C44", "DNP 10uF 50V", C12, {1: "VTX", 2: "GND"}, (52.2, 3.6), 90, desc="center-tap burst storage", dnp=True)
part("C45", "DNP 10uF 50V", C12, {1: "VTX", 2: "GND"}, (52.2, 7.0), 90, desc="center-tap burst storage", dnp=True)
part("R49", "DNP 1k", R08, {1: "VBOOST", 2: "VDRV"}, (31.6, 10.4), 0, desc="external VDRV feed (VDRV_HI_Z=1 pre-driver mode)", dnp=True)
part("D8", "DNP 12V zener", "Diode_SMD:D_SOD-323", {1: "VDRV", 2: "GND"}, (36.8, 11.0), 0, desc="VDRV clamp 12 V (BZT52C12 class, K=VDRV)", dnp=True)

# ---- ADS7042 12-bit 1 MSPS ADC on the envelope (DNP) ----
part("U8", "DNP ADS7042", "Package_SO:VSSOP-8_2.3x2mm_P0.5mm",
     {1: "3V3", 2: "SCLK", 3: "SDO", 4: "ADC_CS", 5: "GND", 6: "AINP", 7: "AVDD", 8: "GND"}, (31.4, 23.6), 0, "C701641",
     "ADS7042IDCUR 12-bit 1 MSPS, ref = AVDD", dnp=True)
part("R31", "DNP 100R", R06, {1: "VOUT_I", 2: "AINP"}, (31.0, 26.0), 0, desc="ADC input R", dnp=True)
part("C40", "DNP 1nF", C06, {1: "AINP", 2: "GND"}, (33.6, 26.4), 90, desc="ADC charge bucket", dnp=True)
part("R32", "DNP 10R", R06, {1: "3V3", 2: "AVDD"}, (28.8, 22.6), 90, desc="AVDD (= reference) RC", dnp=True)
part("C41", "DNP 1uF", C06, {1: "AVDD", 2: "GND"}, (28.6, 24.8), 0, desc="AVDD reference cap", dnp=True)
part("C42", "DNP 100nF", C06, {1: "3V3", 2: "GND"}, (33.4, 24.4), 0, desc="DVDD bypass", dnp=True)

# ======================= Power (bottom) ================================================================================
part("J1", "BAT 3xL91", "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical", {1: "VBAT", 2: "GND"}, (30.0, 46.0), 0, "",
     "battery", hand=True, fixed=True)
part("D5", "B5819W", SOD, {1: "VB", 2: "VBAT"}, (30.6, 41.4), 0, "C8598", "battery OR diode (K=VB)")
C("C1", "10uF 25V", "VB", "GND", (26.4, 41.2), 90, "VB bulk")
part("U2", "TPS63020DSJR", "SonarPod:Texas_DSJ0014A",
     {1: "VINA", 2: "GND", 3: "FB_T", 4: "3V3", 5: "3V3", 6: "TL2", 7: "TL2", 8: "TL1", 9: "TL1", 10: "VB", 11: "VB", 12: "VB",
      13: "GND", 14: "", 15: "GND"}, (12.0, 34.6), 0, "C15483", "buck-boost 3.3 V", fixed=True)
part("L2", "1.5uH SWPA4018S1R5NT", IND, {1: "TL1", 2: "TL2"}, (12.0, 40.0), 180, "C80662", "1.5 uH 4x4", fixed=True)
C("C3", "10uF 25V", "VB", "GND", (15.6, 34.4), 90, "VIN at pins 10-12")
C("C4", "10uF 25V", "VB", "GND", (17.6, 34.4), 90)
C("C5", "22uF 25V", "3V3", "GND", (8.4, 35.0), 90, "VOUT at pins 4-5")
C("C6", "22uF 25V", "3V3", "GND", (6.4, 35.0), 90)
C("C7", "22uF 25V", "3V3", "GND", (4.4, 35.0), 90)
R("R2", "100k", "3V3", "FB_T", (8.2, 31.6), 0, "FB top")
R("R3", "18k", "FB_T", "GND", (10.0, 30.2), 90, "FB bottom")
R("R17", "10R", "VB", "VINA", (14.0, 30.2), 90, "VINA RC")
C("C2", "100nF", "VINA", "GND", (12.2, 30.2), 90)
part("U3", "MT3608", "Package_TO_SOT_SMD:SOT-23-6", {1: "SW_B", 2: "GND", 3: "FB_B", 4: "EN_B", 5: "VB", 6: ""}, (40.0, 38.0), 180,
     "C84817", "boost 24 V", fixed=True)
part("L1", "22uH SRP4020TA-220M", IND, {1: "VB", 2: "SW_B"}, (40.0, 42.2), 0, "C1847949", "22 uH 4x4", fixed=True)
part("D1", "B5819W", SOD, {1: "VBOOST", 2: "SW_B"}, (43.8, 40.3), 270, "C8598", "boost diode", fixed=True)
C("C8", "10uF 50V", "VBOOST", "GND", (46.3, 39.8), 270, "boost out")
C("C9", "10uF 50V", "VBOOST", "GND", (48.6, 39.8), 270)
C("C10", "10uF 25V", "VB", "GND", (36.4, 38.9), 90, "boost in")
R("R4", "200k", "VBOOST", "FB_B", (42.5, 33.7), 180, "FB top 24.1 V")
R("R5", "5.1k", "FB_B", "GND", (42.5, 35.4), 0, "FB bottom")
R("R6", "100k", "EN_B", "GND", (37.4, 35.7), 0, "EN pull-down")
part("TP4", "VBOOST", TP, {1: "VBOOST"}, (47.6, 35.6), desc="scope: 24 V")
part("TP5", "3V3", TP, {1: "3V3"}, (2.6, 31.0))
part("TP6", "GND", TP, {1: "GND"}, (2.6, 33.2))

# ======================= connectors (hand-soldered) ======================================================================
part("J3", "HALL", "Connector_JST:JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical", {1: "3V3", 2: "GND", 3: "HALL"}, (17.0, 46.0), 0,
     "", "Hall on the flag arm", hand=True, fixed=True)
part("J4", "HEAD", "Connector_JST:JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical", {1: "3V3", 2: "GND", 3: "BTN", 4: "LED"}, (4.6, 46.6), 0,
     "", "head: button + LED", hand=True, fixed=True)
for _i, (_x, _y) in enumerate([(51.4, 47.4), (51.4, 32.0), (2.6, 41.6)], 1):
    part(f"H{_i}", "M2", "MountingHole:MountingHole_2.2mm_M2", {}, (_x, _y), fixed=True)

# SGND: B.Cu zone under the receiver (In2 GND above), joined by vias from each SGND pad
SGND_ZONE_B = [(32.4, 11.4), (37.2, 11.4), (37.2, 15.2), (48.2, 15.2), (48.2, 18.9), (51.6, 18.9), (51.6, 21.1), (48.2, 21.1),
               (48.2, 27.0), (36.6, 27.0), (36.6, 13.4), (32.4, 13.4)]
KEEPOUT_B = [  # no B.Cu tracks under the receiver and the two switchers
    [(29.0, 11.2), (48.4, 11.2), (48.4, 27.4), (29.0, 27.4)],
    [(34.4, 32.0), (50.6, 32.0), (50.6, 45.0), (34.4, 45.0)],
    [(3.0, 29.2), (19.4, 29.2), (19.4, 42.6), (3.0, 42.6)],
]

# ---------------- v0.5 round 2: 58 mm wide (TUSS section +4 mm, filters +1.5 mm) to relieve the receiver area -------
BOARD_W = 58.0
for _r in ("D8", "R49"): del P[_r]      # external-VDRV option dropped: test pre-driver with the internal VDRV regulator first
def _sx(x): return x + 4.0 if x > 29.0 else (x + 1.5 if x > 22.5 else x)
for _r, _p in P.items():
    if _r == "J5": _p["pos"] = (_p["pos"][0] + 2.0, _p["pos"][1]); continue
    _p["pos"] = (_sx(_p["pos"][0]), _p["pos"][1])
P["R30"]["pos"] = (26.4, 9.8)
# TUSS section back up 3 mm (the extra width gives it room under the USB-C): the ESP->TUSS bus runs straight across
# above the filter column instead of through it
for _r in ("U1", "R7", "C11", "C12", "C17", "C13", "C14", "R40", "R41", "R8B", "R8", "C15", "D7", "C16", "FB1", "R9", "D3",
           "C43", "L3", "J2", "TP3", "U8", "R31", "C40", "R32", "C41", "C42", "R30", "R48"):
    P[_r]["pos"] = (P[_r]["pos"][0], P[_r]["pos"][1] - 3.0)
SGND_ZONE_B = [(x, y - 3.0) for x, y in SGND_ZONE_B]
KEEPOUT_B[0] = [(x, y - 3.0) for x, y in KEEPOUT_B[0]]
P["H2"]["pos"] = (55.4, 29.8)
# ADS7042 group out of the TUSS fan-out area, into the free space below the ESP->TUSS bus
for _r, _xy in {"U8": (28.6, 28.2), "R31": (31.8, 27.4), "C40": (31.8, 29.2), "R32": (25.4, 27.2), "C41": (25.4, 29.0),
                "C42": (28.6, 30.6)}.items():
    P[_r]["pos"] = _xy; P[_r]["rot"] = 0
P["J6"]["pos"] = (31.0, 11.0)
# keep the ESP->TUSS bus corridor (x 22-36, y 7-16) free: filter column moves below it, still next to the ADC pins
for _r, _xy in {"C21": (24.0, 17.0), "R11": (27.0, 17.0), "C20": (24.0, 18.6), "R10": (27.0, 18.6),
                "C23": (24.0, 20.2), "R15": (27.0, 20.2), "R14": (30.0, 20.2), "C32": (24.0, 21.8), "R20": (27.0, 21.8),
                "C31": (24.0, 23.4), "C30": (27.2, 23.4), "TP3": (30.2, 17.4)}.items():
    P[_r]["pos"] = _xy; P[_r]["rot"] = 0
P["R30"]["pos"] = (23.6, 1.8); P["R30"]["rot"] = 90
P["C17"]["pos"] = (37.5, 10.9); P["C17"]["fixed"] = True        # CFLT straight above pin 18
del P["C45"]          # one burst-storage cap on the center tap is enough for a test fit
SGND_ZONE_B = [(_sx(x), y) for x, y in SGND_ZONE_B]
KEEPOUT_B = [[(_sx(x), y) for x, y in k] for k in KEEPOUT_B]

# ---------------- v0.5 round 3: TUSS4470 rotated 270 so drive (OUTA/OUTB) and receive (INN/INP/SGND) both exit at the
# bottom/right, digital at the top/left facing the ESP32; transformer stage below J2; simplified option set ----------
for _r in ("D3", "R9", "R47", "R48"): del P[_r]   # TVS, FB1 alternative, battery center-tap, XB-GND link (= bridge P1 pins 4-6)
P["U1"]["pos"] = (37.5, 15.0); P["U1"]["rot"] = 270
_new = {  # ref: ((x, y), rot)
    "C11": ((40.6, 14.0), 90), "R7": ((42.4, 13.4), 270), "C17": ((43.0, 16.0), 0), "C12": ((45.0, 18.0), 0),
    "R41": ((41.2, 19.7), 0), "R40": ((39.4, 22.0), 270),
    "C16": ((35.6, 22.0), 270), "C15": ((37.0, 22.2), 90), "R8": ((37.0, 24.6), 90), "R8B": ((39.4, 26.0), 180),
    "D7": ((34.6, 24.6), 0), "FB1": ((42.6, 22.6), 0), "C13": ((33.8, 21.4), 90), "C14": ((32.2, 21.4), 90),
    "TP3": ((30.2, 20.4), 0),
    "J2": ((53.8, 21.0), 90), "C43": ((50.2, 19.6), 90), "L3": ((47.6, 22.6), 0),
    "Q2": ((41.0, 29.4), 0), "Q1": ((41.0, 32.4), 0), "R43": ((38.4, 29.0), 0), "R42": ((38.4, 32.0), 0),
    "R45": ((38.4, 30.5), 0), "R44": ((38.4, 33.5), 0),
    "P1": ((44.5, 32.3), 90), "C44": ((50.4, 36.4), 0), "R46": ((54.6, 36.4), 90),
    "R30": ((23.6, 1.8), 90),
}
for _r, (_xy, _rot) in _new.items():
    P[_r]["pos"] = _xy; P[_r]["rot"] = _rot
P["J2"]["fixed"] = True; P["P1"]["fixed"] = True
# power section and the bottom connectors down 3 mm to make room for the transformer stage; board 58 x 53
BOARD_H = 53.0
for _r in ("U3", "L1", "D1", "C8", "C9", "C10", "R4", "R5", "R6", "TP4", "J1", "J3", "J4", "D5", "C1", "U2", "L2", "C3", "C4",
           "C5", "C6", "C7", "R2", "R3", "R17", "C2", "TP5", "TP6", "H1", "H3"):
    P[_r]["pos"] = (P[_r]["pos"][0], P[_r]["pos"][1] + 3.0)
P["H2"]["pos"] = (55.4, 27.6)
SGND_ZONE_B = None                      # SGND is now a routed net (C16, C17, U1.13, FB1, J2.3): no B-side island
KEEPOUT_B = [
    [(33.0, 19.6), (40.0, 19.6), (40.0, 27.6), (33.0, 27.6)],              # under the receive network only
    [(KEEPOUT_B[1][0][0], 35.0), (KEEPOUT_B[1][1][0], 35.0), (KEEPOUT_B[1][2][0], 48.0), (KEEPOUT_B[1][3][0], 48.0)],
    [(3.0, 32.2), (19.4, 32.2), (19.4, 45.6), (3.0, 45.6)],
]

# ---------------- v0.5 round 4: hand placement of the TUSS4470 neighbourhood (computed pin-by-pin, no crossings) --------
del P["R30"]; P["U1"]["pins"][19] = ""; P["U4"]["pins"][16] = ""     # OUT4 comparator output dropped (firmware: O4 = -1)
_fix = {
    "C16": ((33.6, 19.4), 270), "C15": ((36.6, 19.4), 180), "R8": ((39.0, 21.8), 90), "R8B": ((41.8, 24.5), 180),
    "D7": ((36.0, 22.6), 0), "R40": ((40.9, 18.4), 0), "R41": ((41.7, 16.4), 0), "C12": ((44.6, 14.4), 0),
    "C17": ((42.8, 12.4), 0), "C11": ((40.4, 10.8), 90), "R7": ((38.6, 10.0), 270), "FB1": ((45.4, 18.2), 0),
    "C43": ((49.4, 19.8), 90), "L3": ((47.0, 26.4), 0), "P1": ((45.0, 33.0), 90),
    "Q2": ((40.9, 29.8), 0), "Q1": ((40.9, 33.4), 0), "R43": ((37.0, 29.4), 0), "R45": ((37.0, 30.9), 0),
    "R42": ((37.0, 32.4), 0), "R44": ((37.0, 33.9), 0), "C44": ((50.6, 36.6), 0), "R46": ((53.6, 33.4), 90),
    "U8": ((26.9, 31.2), 0), "R31": ((30.8, 30.4), 0), "C40": ((30.8, 32.0), 0), "R32": ((22.8, 30.4), 0),
    "C41": ((22.8, 32.0), 0), "C42": ((26.9, 33.8), 0),
}
for _r, (_xy, _rot) in _fix.items():
    P[_r]["pos"] = _xy; P[_r]["rot"] = _rot; P[_r]["fixed"] = True
for _r, (_xy, _rot) in {"C15": ((36.1, 19.4), 180), "R8": ((36.9, 21.8), 90), "R8B": ((40.5, 23.8), 180),
                        "D7": ((34.2, 23.9), 0), "FB1": ((39.6, 20.4), 0), "J6": ((22.0, 2.2), 0)}.items():
    P[_r]["pos"] = _xy; P[_r]["rot"] = _rot; P[_r]["fixed"] = True
KEEPOUT_B = KEEPOUT_B[1:]
P["C13"]["pos"] = (33.4, 16.6); P["C13"]["rot"] = 180; P["C13"]["fixed"] = True     # CVDD right at pin 10
P["C14"]["pos"] = (30.9, 18.9); P["C14"]["rot"] = 90; P["C14"]["fixed"] = True
P["H3"]["pos"] = (55.4, 2.6); P["TP5"]["pos"] = (21.0, 37.0); P["TP6"]["pos"] = (23.2, 37.0)   # free the left-edge channel   # receive area: F traces sit over In1 GND and B traces under In2 GND -> no B keepout needed there
del P["J6"]; P["U5"]["pins"][1] = ""                       # LoRa antenna: the module's IPEX (LCSC: "IPEX interface")
for _r, (_xy, _rot) in {"D4": ((40.4, 1.8), 180), "R23": ((44.0, 5.0), 0), "R24": ((44.0, 6.6), 0)}.items():
    P[_r]["pos"] = _xy; P[_r]["rot"] = _rot; P[_r]["fixed"] = True
for _r, _xy in {"C21": (25.1, 17.0), "R11": (28.1, 17.0), "C20": (25.1, 19.2), "R10": (28.1, 19.2), "C23": (25.1, 21.4),
                "R15": (28.1, 21.4), "R14": (30.4, 22.0), "C32": (25.1, 23.6), "R20": (28.1, 23.6), "C31": (25.1, 25.8),
                "C30": (28.3, 25.8), "TP3": (31.6, 27.4)}.items():
    P[_r]["pos"] = _xy; P[_r]["rot"] = 90 if _r == "R14" else 0; P[_r]["fixed"] = True

# ======================= v0.6: LoRa on TOP (machine-placed), ESP32 module on the BOTTOM (hand), no external ADC ===========
# Everything JLC can place is on the top side; the only hand-soldered SMD part is the ESP32 module (bottom) + THT headers.
BOARD_NAME = "sonar_pod_v06"
for _r in ("U8", "R31", "C40", "R32", "C41", "C42"): del P[_r]           # ADS7042 option removed (not worth it: see README)
# ESP32 on the bottom, rot 0 (seen from the top: mirrored -> pins 1-14 on the RIGHT, pin 1 at the top, U.FL at the top).
# Pin order on the right side is reversed vs v0.5, so the TUSS bus is re-assigned to keep it crossing-free:
#   top->bottom: IO4 VPWR, IO5 NTC, IO6 NCS, IO7 SCLK, IO15 SDI, IO16 SDO, IO17 TS_IO1, IO18 TS_IO2, IO8 VOUT (ADC1_CH7)
_u4 = P["U4"]["pins"]
_u4.update({4: "VPWR_ADC", 5: "NTC_ADC", 6: "NCS", 7: "SCLK", 8: "SDI", 9: "SDO", 10: "TS_IO1", 11: "TS_IO2", 12: "VOUT",
            15: ""})                                                        # IO3 free (was ADC_CS)
P["U4"].update(side="B", rot=0, pos=(12.2, 13.0), hand=True,
               desc="ESP32-S3-WROOM-1U-N8 (LCSC C2980297): BOTTOM side, HAND-SOLDERED. N4/N16/N8R2 also fit.")
P["U4"]["handsolder"] = True
# Ra-01SH on top, rot 180 (SPI pins 10-15 on the left, over the ESP32 IO38-IO44 pins), JLC-assembled in the lora variant
P["U5"].update(side="F", rot=180, pos=(11.2, 13.0), handsolder=False, fixed=True,
               desc="SX1262 915 MHz, TOP side, JLC-assembled (lora variant). Antenna: module IPEX.")
for _r, _xy in {"C37": (20.6, 23.6), "C36": (18.2, 23.6), "R29": (4.2, 23.6)}.items():
    P[_r].update(side="F", handsolder=False, pos=_xy, rot=0, fixed=False)
P["C36"]["desc"] = "LoRa bulk"
# ESP32 decoupling next to pins 2/3 (top side, via to the bottom pads)
for _r, (_xy, _rot) in {"C31": ((23.2, 5.8), 90), "C30": ((23.2, 2.4), 90)}.items():
    P[_r].update(pos=_xy, rot=_rot, fixed=True)
for _r, _xy in {"R20": (25.1, 25.8), "C32": (28.1, 25.8)}.items():      # EN RC into the freed C30/C31 spots
    P[_r].update(pos=_xy, rot=0, fixed=True)
P["R20"]["fixed"] = True; P["C32"]["fixed"] = True

# ======================= v0.7: ADS7042 external ADC back, FITTED (JLC-placed) ==========================================
BOARD_NAME = "sonar_pod_v07"
P["U4"]["pins"][15] = "ADC_CS"                                   # IO3
part("U8", "ADS7042IDCUR", "Package_SO:VSSOP-8_2.3x2mm_P0.5mm",
     {1: "3V3", 2: "SCLK", 3: "SDO", 4: "ADC_CS", 5: "GND", 6: "AINP", 7: "AVDD", 8: "GND"}, (26.6, 29.4), 0, "C701641",
     "12-bit 1 MSPS SAR ADC on the sonar envelope, ref = AVDD; shares SCLK/SDO with the TUSS4470 (both tri-state SDO)")
R("R31", "100R", "VOUT_I", "AINP", (30.0, 28.6), 0, "ADC input R")
C("C40", "1nF", "AINP", "GND", (30.0, 30.2), 0, "ADC charge bucket")
R("R32", "10R", "3V3", "AVDD", (23.2, 28.6), 0, "AVDD (= reference) RC")
C("C41", "1uF", "AVDD", "GND", (23.2, 30.2), 0, "AVDD reference cap")
C("C42", "100nF", "3V3", "GND", (26.6, 31.8), 0, "DVDD bypass")
P["C20"]["rot"] = 180; P["R10"]["rot"] = 180
P["R11"]["rot"] = 180; P["C21"]["rot"] = 180     # VOUT_I pad of R11 faces the TUSS, VOUT pads of R11/C21 face each other
# ADC group right under the TUSS VOUT pin (short VOUT_I branch); packer nudges them into free space
for _r, (_xy, _rot) in {"R31": ((32.0, 24.8), 0), "C40": ((35.2, 27.4), 90), "U8": ((31.6, 27.0), 0),
                        "C42": ((31.6, 29.4), 0), "R32": ((28.8, 28.2), 90), "C41": ((28.8, 30.4), 0)}.items():
    P[_r].update(pos=_xy, rot=_rot, fixed=False)
for _r, (_xy, _rot) in {"U8": ((32.0, 27.0), 0), "R31": ((30.75, 24.25), 0), "C40": ((35.75, 27.85), 0),
                        "C42": ((31.75, 29.5), 0)}.items():
    P[_r].update(pos=_xy, rot=_rot, fixed=True)      # packed positions frozen
for _r, (_xy, _rot) in {"C41": ((35.6, 26.0), 0), "R32": ((35.6, 29.2), 0)}.items():   # AVDD RC on the pin-7 side
    P[_r].update(pos=_xy, rot=_rot, fixed=False)     # NTC pads of the NTC filter face each other (short direct link)

SILK_LABELS = {   # connector pin names on the silkscreen (what to solder where)
    "J1": (0, -3.1, {1: ("BAT+", -0.8, -3.1), 2: ("BAT-", 0.8, -3.1)}),
    "J3": (0, -3.6, {1: ("3V3", -0.4, -3.6), 2: "GND", 3: ("HALL", 0.7, -3.6)}),
    "J4": (0, -2.9, {1: "3V3", 2: ("GND", 0, -3.8), 3: "BTN", 4: ("LED", 0, -3.8)}),
    "J2": (-2.5, 0, {1: "XA", 2: "XB", 3: "SH", 4: "NTC", 5: "NG"}),
    "P1": (0, 0, {1: ("DA", 0, 1.7), 3: ("VTX", 0, 1.7), 5: ("XA", 0.2, 1.7), 2: ("DB", 0, -1.55), 4: ("GND", 0, -1.55),
                  6: ("XB", 0, -1.55)}),
}
SILK_LABELS["C44"] = (0, 0, {})                  # hides the C44 designator (collides with the P1 pin names); see README
SILK_NOTES = [("ESP32-S3-WROOM-1U (hand solder)", 12.2, 24.4, "B")]
del P["TP3"]                                     # VOUT_I test pad dropped: probe the envelope on R11 (no stub on the line)

def nets():
    n = {}
    for ref, p in P.items():
        for pin, net in p["pins"].items():
            if net: n.setdefault(net, []).append((ref, pin))
    return n

if __name__ == "__main__":
    n = nets()
    for k in sorted(n, key=lambda k: -len(n[k])): print("%-10s %s" % (k, " ".join(f"{r}.{p}" for r, p in n[k])))
    print("single-pin nets:", [k for k in n if len(n[k]) == 1])
    print("parts", len(P))

# ======================= v0.8: review fixes (schematic + placement for a hand-guided route) ==============================
# Review (2026-10-15, three passes against the datasheets and the routed v0.7): pin maps all correct; the defects were in
# the autorouted analog layout and a few parts. Changes:
#   - SGND dropped: U1 pin 13, CINN (C16) and CFLT (C17) return to the GND planes through their own vias (TI: the ferrite
#     split is "best practice, not required"; the v0.7 router had routed C17's return 40 mm out through the transducer
#     connector). The cable shield (J2.3, net SH) still reaches GND through the ferrite FB1.
#   - XA/XB go straight from J2 to the links / receive network (were 43 mm, through the DNP transformer header).
#   - Transformer-option parts (Q1/Q2/R42-R45, P1, C44, R46) moved away from the ADS7042 group; the OUTA/OUTB stubs to
#     them run on B.Cu, nowhere near the ADC input.
#   - VBOOST (24 V) kept on the east edge: R7/C11 moved to the VPWR corner, R14 (VPWR sense) up by R7, new C48 2.2 uF on
#     VPWR (TI Table 8-1 "CPWR2"), VDRV cap C12 closer to pin 17.
#   - Pull-ups: R33 10k on ADC_CS (IO3 floats at reset / in deep sleep), R34 10k on NCS. Pull-downs R35/R36 100k on
#     IO1/IO2 (a floating burst input at boot). USB ESD array U9 (USBLC6-2SC6) at the connector.
#   - MT3608: L1 -> Sunlord SWPA4030S100MT 10 uH, Isat 2.4 A (was 22 uH / 1.4 A); two more 10 uF 50 V on VBOOST
#     (DC-bias derating: ~14 uF effective instead of ~7).
#   - ADS7042 DVDD cap C42 100 nF -> 1 uF (datasheet minimum 220 nF when AVDD/DVDD share a source).
#   - VOUT_I leaves the TUSS4470 and turns south at once (R11 moved next to R31, below the filter column).
#   - H2 moved from the right edge to the bottom-left (the module side was unsupported); J3 shifted right.
#   Kept on purpose: TPS63020 divider 100k/18k (28 uA = 0.7 mAh/day, nothing next to the Hall sensor); C40 X7R (a log
#   envelope does not care); X5R 10 uF 50 V (Basic part, more of them instead of an Extended X7R).
BOARD_NAME = "sonar_pod_v09"
# --- nets ---
for _r in ("U1",): P[_r]["pins"][13] = "GND"
P["C16"]["pins"] = {1: "INN", 2: "GND"}
P["C17"]["pins"] = {1: "FLT", 2: "GND"}
P["J2"]["pins"][3] = "SH"; P["FB1"]["pins"] = {1: "SH", 2: "GND"}
P["FB1"]["desc"] = "cable shield (J2.3) to GND through a ferrite"
SILK_LABELS["J2"] = (-2.5, 0, {1: "XA", 2: "XB", 3: "SH", 4: "NTC", 5: "NG"})
R("R33", "10k", "3V3", "ADC_CS", (28.6, 28.2), 90, "ADS7042 CS pull-up (IO3 floats at reset and in deep sleep)")
R("R34", "10k", "3V3", "NCS", (37.5, 10.4), 270, "TUSS4470 NCS pull-up")
R("R35", "100k", "TS_IO1", "GND", (22.0, 25.8), 0, "IO1 pull-down (no burst from a floating pin at boot)")
R("R36", "100k", "TS_IO2", "GND", (22.0, 27.4), 0, "IO2 pull-down")
part("U9", "USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6",
     {1: "USB_DN", 2: "GND", 3: "USB_DP", 4: "USB_DP", 5: "VBUS", 6: "USB_DN"}, (37.4, 6.2), 0, "C7519", "USB ESD array", fixed=True)
C("C46", "10uF 50V", "VBOOST", "GND", (55.25, 42.75), 270, "boost out (DC-bias derating)")
C("C47", "10uF 50V", "VBOOST", "GND", (49.0, 47.9), 270, "boost out")
part("C48", "2.2uF 50V", C12, {1: "VPWR", 2: "GND"}, (46.6, 11.0), 270, "C50254", "CPWR2 bulk on VPWR (TI Table 8-1)")
P["C42"]["value"] = "1uF"; P["C42"]["lcsc"] = "C15849"; P["C42"]["desc"] = "DVDD bypass (>= 220 nF when AVDD/DVDD share a source)"
P["L1"].update(value="10uH SWPA4030S100MT", lcsc="C38117", desc="10 uH 4x4x3, Isat 2.4 A, 130 mOhm (MT3608 has no soft-start)")
# --- placement (TUSS4470 neighbourhood, hand-placed pin by pin; all fixed) ---
_v8 = {   # ref: ((x, y), rot)
    "C17": ((42.6, 13.3), 0),      # CFLT at pin 18, GND via at its pad
    "C12": ((45.9, 15.4), 0),      # VDRV cap, 4.3 mm from pin 17 on a straight 0.4 mm trace
    "R41": ((42.0, 16.7), 0),      # OUTB link
    "R40": ((38.5, 19.4), 270),     # OUTA link, straight below pin 15
    "C11": ((40.3, 12.0), 90),     # pad 1 (VPWR) at the bottom, by pin 20      # CPWR1
    "R7":  ((43.6, 10.6), 270),     # RPWR, fed from the east-edge VBOOST trunk at y 8
    "C48": ((46.6, 11.0), 90),    # CPWR2 (VPWR pad at the bottom)
    "R14": ((40.6, 9.2), 0),       # VPWR sense divider top, off the trunk; its 10k/100n stay at the ESP32 pin
    "FB1": ((49.4, 13.0), 90),    # shield ferrite, SH pad at the bottom toward J2.3
    "C43": ((45.1, 19.75), 90),    # tuning cap across XA (y 21) / XB (y 18.5)
    "L3":  ((48.6, 19.75), 90),    # tuning inductor across the same two lines
    "R8B": ((43.6, 24.4), 180),    # RX series 1206: XA pad east, RIN1 pad west toward R8
    "R42": ((40.2, 27.4), 270), "R44": ((40.2, 30.5), 270), "R43": ((42.8, 27.4), 270), "R45": ((42.8, 30.5), 270),
    "Q1":  ((41.0, 34.0), 0), "Q2": ((44.9, 33.8), 0),
    "P1":  ((49.0, 31.0), 90), "C44": ((51.5, 34.5), 0), "R46": ((55.0, 34.6), 90),
    "R11": ((27.4, 23.6), 180), "C21": ((25.2, 27.6), 180),    # VOUT filter next to R31 (VOUT_I comes straight down)
    "C14": ((31.2, 21.6), 90),     # VDD bulk, off the VOUT_I corridor
    "R31": ((30.75, 24.25), 0),
    "H2":  ((15.6, 50.6), 0), "J3": ((21.5, 49.0), 0),
}
for _r, (_xy, _rot) in _v8.items():
    P[_r]["pos"] = _xy; P[_r]["rot"] = _rot; P[_r]["fixed"] = True
P["C43"]["pins"] = {1: "XA", 2: "XB"}; P["L3"]["pins"] = {1: "XA", 2: "XB"}      # rot 90: pad 1 at the bottom = XA line (y 21), pad 2 top = XB (y 18.5)
P["C17"]["pins"] = {1: "FLT", 2: "GND"}; P["C11"]["pins"] = {1: "VPWR", 2: "GND"}
P["C46"]["fixed"] = True
KEEPOUT_B = [k for k in KEEPOUT_B]
SILK_LABELS["P1"] = (0, 0, {1: ("DA", 0, 1.7), 3: ("VTX", 0, 1.7), 5: ("XA", 0.2, 1.7), 2: ("DB", 0, -1.55), 4: ("GND", 0, -1.55), 6: ("XB", 0, -1.55)})
# v0.8.1: the Ra-01SH exists with an IPEX socket (LCSC C2764087 is that one) or with an antenna pad only. So that either
# module works, its ANT castellation (pin 1) goes to a hand-fitted U.FL (J6, DNP) 3 mm away; leave J6 off with an IPEX module.
P["U5"]["pins"][1] = "LORA_ANT"
part("J6", "DNP U.FL", "Connector_Coaxial:U.FL_Hirose_U.FL-R-SMT-1_Vertical", {1: "LORA_ANT", 2: "GND"}, (21.3, 24.4), 270,
     "C88374", "LoRa antenna U.FL for a pad-only Ra-01SH (not needed with the IPEX module)", dnp=True, variant="lora", fixed=True)
P["R20"]["pos"] = (25.3, 25.8); P["C32"]["pos"] = (28.3, 25.8)        # 0.2 mm east: room for J6

# ======================= v0.9: JLC-assembled transformer drive ("xfmr" variant), direct drive unchanged ====================
# Three variants from one board: tipup (direct drive), lora (direct drive + Ra-01SH), xfmr (= tipup + transformer stage).
# Transformer: TDK B78416A2386A003 (EP6 SMD, 300 kHz, N1a:N1b:N2 = 1:1:9, 0.23 mH on pins 4-6). Pin map read from the TDK
# data sheet drawing (schematic IND1879-2, PCB layout IND1867-Q, page 3, October 2021):
#   N1a = pins 1-2, N1b = pins 2-3 (pin 2 = primary centre tap), N2 = pins 4-6 ("6 (GND)"), dots on pins 2, 3 and 4.
#   Land pattern (top view): pads 1.2 x 2.5 mm; row 1-2-3 at 2.2 mm pitch; pin 6 above pin 1, pin 4 above pin 3 (no pin 5);
#   9.2 mm from the bottom edge of row 1-3 to the top edge of row 6/4 -> row centres 6.7 mm apart. Body 7.6 x 9 mm max.
# Nets: 1 = DB (drain B), 2 = VTX (centre tap), 3 = DA (drain A) (push-pull: which half OUTA drives does not matter), 4 = XA (secondary hot -> J2.1 + receive path), 6 = GND
# (TDK: "Connect pin 6 on PCB to GND"). The transducer low side XB is tied to GND by R48 (xfmr only) at the connector end.
BOARD_NAME = "sonar_pod_v09"
VARIANTS = ("tipup", "lora", "xfmr", "xfmr_lora")   # xfmr = tipup + transformer; xfmr_lora = lora + transformer
XF = {"xfmr", "xfmr_lora"}; DD = {"tipup", "lora"}
LORA = {"lora", "xfmr_lora"}
FOLDER = {"tipup": "tipup_direct", "lora": "lora_direct", "xfmr": "tipup_xfmr", "xfmr_lora": "lora_xfmr"}
def fitted(ref, var):
    p = P[ref]
    if "fit" in p: return var in p["fit"]
    if p.get("dnp"): return False
    v = p.get("variant")
    return v is None or v == var or (v == "lora" and var in LORA)
def val(ref, var):
    """(value, lcsc) of a part in a variant (per-variant overrides in p['vals']; xfmr_lora uses the xfmr values)"""
    p = P[ref]; vals = p.get("vals", {})
    if var in vals: return vals[var]
    if var == "xfmr_lora" and "xfmr" in vals: return vals["xfmr"]
    return (p["value"], p["lcsc"])
_part0 = part
def part(ref, *a, fit=None, **kw):
    _part0(ref, *a, **kw)
    if fit is not None: P[ref]["fit"] = set(fit)
for _r in ("P1", "Q2"): del P[_r]
SILK_LABELS.pop("P1", None); SILK_LABELS.pop("C44", None)
EP6 = "SonarPod:TDK_EP6_B78416A2386A003"
part("T1", "B78416A2386A003", EP6, {1: "DB", 2: "VTX", 3: "DA", 4: "XA", 6: "GND"}, (51.05, 28.1), 90, "",
     "TDK EP6 SMD transformer 300 kHz 1:1:9, 0.23 mH (4-6). NOT at LCSC: JLC Global Sourcing (Digi-Key/Mouser), EOL",
     fixed=True, fit=XF)
P["T1"]["mpn"] = "B78416A2386A003"; P["T1"]["mfr"] = "TDK"
part("Q1", "AOSD62666E", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm",
     {1: "GND", 2: "GB", 3: "GND", 4: "GA", 5: "DA", 6: "DA", 7: "DB", 8: "DB"}, (52.1, 35.4), 0, "C541719",
     "dual N-FET 60 V, 19 mOhm @ 4.5 V, IDM 38 A, VGS +-20 V (AOS pinout: 1 S2 2 G2 3 S1 4 G1 5-6 D1 7-8 D2)",
     fixed=True, fit=XF)
P["R42"].update(value="10R", lcsc="C22859", dnp=False, fit=XF, pins={1: "OUTA", 2: "GA"}, desc="gate R A (xfmr)")
P["R43"].update(value="10R", lcsc="C22859", dnp=False, fit=XF, pins={1: "OUTB", 2: "GB"}, desc="gate R B (xfmr)")
P["R44"].update(value="10k", lcsc="C25804", dnp=False, fit=XF, pins={1: "GA", 2: "GND"}, desc="gate pull-down A (xfmr)")
P["R45"].update(value="10k", lcsc="C25804", dnp=False, fit=XF, pins={1: "GB", 2: "GND"}, desc="gate pull-down B (xfmr)")
P["C44"].update(value="10uF 50V", lcsc="C13585", dnp=False, fit=XF, desc="centre-tap HF storage at the FET sources (xfmr)")
P["R46"].update(value="10R", lcsc="C17415", dnp=False, fit=XF, pins={1: "VBOOST", 2: "VTX"},
                desc="centre-tap feed from VBOOST, 10 Ohm keeps the burst off VPWR (xfmr)")
part("C49", "1000uF 16V", "Capacitor_SMD:CP_Elec_10x10", {1: "VTX", 2: "GND"}, (31.8, 36.8), 180, "C3359",
     "centre-tap reservoir 1000 uF 16 V alu 10x10.2 (xfmr): a 32-cycle burst takes 4-18 mJ", fixed=True, fit=XF)
part("R48", "0R", R06, {1: "XB", 2: "GND"}, (49.0, 17.6), 0, "C21189",
     "transducer low side XB to GND (xfmr only; direct drive: NOT fitted, XB is driven by OUTB)", fixed=True, fit=XF)
P["C43"].update(value="1.2nF 630V C0G", lcsc="C3851387", dnp=False, fit=XF,
                desc="secondary tuning cap 1.2 nF C0G 630 V (0.23 mH + transducer 1.5 nF -> 199 kHz); DNP in direct drive")
P["D7"].update(value="BAV99", dnp=False, fit=XF, desc="receive clamp +-0.7 V on RINP (xfmr)")
# receive series resistor: two 1206 in series (XA -> R8B -> RIN0 -> R8C -> RIN1); 0R + 0R in direct drive
P["R8B"].update(pins={1: "XA", 2: "RIN0"}, value="0R", lcsc="C17888", vals={"xfmr": ("1.1k", "C17889")},
                desc="RX series 1/2: 0R direct drive, 1.1k 1206 xfmr (200 V each, >= 250 V across the pair)")
part("R8C", "0R", R12, {1: "RIN0", 2: "RIN1"}, (41.1, 25.91), 180, "C17888",
     "RX series 2/2: 0R direct drive, 1.1k 1206 xfmr", fixed=True)
P["R8C"]["vals"] = {"xfmr": ("1.1k", "C17889")}
# direct-drive links: R40 (OUTA-XA) becomes 1206 so its pads keep >= 1 mm when XA carries the +-110 V secondary
P["R40"].update(fp=R12, lcsc="C17888", fit=DD, desc="direct drive link A, 1206 for creepage (NOT fitted in xfmr)")
P["R41"].update(fit=DD, desc="direct drive link B (NOT fitted in xfmr)")
P["R4"].update(vals={"xfmr": ("75k", "C23242")}, desc="FB top: 200k -> 24.1 V (direct drive); 75k -> 9.4 V (xfmr centre tap)")
del P["L3"]   # v0.9: shunt inductor dropped (not needed with the 0.23 mH TDK part, D119); its space holds R48
VALUE_NOTE = {"R4": "200k / 75k xfmr", "R8B": "0R / 1.1k xfmr", "R8C": "0R / 1.1k xfmr", "R40": "0R (DNP xfmr)",
              "R41": "0R (DNP xfmr)"}
# --- placement (all fixed; coordinates worked out pad by pad, see README v0.9) ---
for _r, (_xy, _rot) in {
    "R8B": ((44.5, 24.45), 270),    # XA pad on top (tap from the XA line), RIN0 at the bottom
    # R8C lies below-left of R8B (RIN0 pads abut); its RIN1 pad is 2.9 mm below the XA line / R40
    "R40": ((39.6, 20.15), 270),    # 1206: OUTA pad top, XA pad bottom; >= 1.1 mm to R8/C15 (RINP)
    "R42": ((40.2, 28.8), 270), "R43": ((42.8, 28.8), 270),         # gate resistors at the end of the OUTA/OUTB stubs
    "R44": ((40.2, 31.8), 270), "R45": ((42.8, 31.8), 270),       # gate pull-downs right below them
    "Q1": ((52.1, 37.4), 0),         # drains (right column) under the T1 primary column, gates/sources face west
    # Q1 half 1 (G1 pin 4, D1 pins 5-6) = A side (OUTA, R42, T1.3); half 2 (G2 pin 2, D2 pins 7-8) = B side (OUTB, R43, T1.1)
    "C44": ((51.6, 33.45), 180),     # between T1 and Q1: VTX pad east (fed under the T1 body), GND pad west at S2
    "R46": ((39.8, 35.5), 180),      # VBOOST -> VTX, VTX pad next to the 1000 uF
    "R4": ((43.8, 36.75), 180), "R5": ((43.8, 38.5), 0),
    "TP4": ((54.5, 6.6), 0),
}.items():
    P[_r]["pos"] = _xy; P[_r]["rot"] = _rot; P[_r]["fixed"] = True
HV_NETS = ["XA"]                  # secondary hot: 1.0 mm clearance (creepage for +-110 V) in DRC, zone fill and router
TITLE_POS = (19.6, 31.0)
# F.Cu track/via keep-out over the hand-fitted U.FL J6 (its mask opening exposed a routed track in the first v0.9 route)
KEEPOUT_F = [[(18.9, 23.95), (23.7, 23.95), (23.7, 26.7), (18.9, 26.7)]]
# v0.9 (D122): DNP damping resistor across the tuned secondary (XA -> GND), value set at the bench if the tank rings
part("R50", "DNP 10k", R08, {1: "XA", 2: "GND"}, (49.5, 21.95), 270, "C17414",
     "secondary damping (DNP; fit 4.7k-22k 0805 if the ring-down grows with the transformer)", fixed=True, fit=set())

# ======================= v1.0: three drives on one board: 20 V, 33 V (software), transformer ~216 V p-p (links) ============
# Frank (2026-11-21): "work all three options with a way to switch it", "don't forget the enable pin", "minimise the noise".
#   20 V <-> 33 V: from the firmware. The boost now makes 17.4 V and a diode-capacitor doubler on its switch node makes VDBL
#     (~34.5 V nominal, 36.0 V worst case = the TUSS4470 VPWR limit; the MT3608 stops at 28 V). VPWR is always fed from VDBL (R7 10R + C11 / C48, as before). 20 V = the TUSS4470's own
#     VDRV regulator (vmode 0). 33 V = external VDRV (vmode 2): Q3 (P-FET, on when IO10 VDRV_EXT is high) feeds VDRV from VDBL
#     through the two diodes of D10, so VDRV stays ~1.1 V under VPWR (datasheet: VPWR > VDRV + 0.3 V), and R58 bleeds VDRV
#     when it is switched off. IO10 has a pull-down: a board boots in the 20 V state.
#   direct <-> transformer: 0R links (the transducer wiring changes, and the secondary carries +-110 V: not switchable by a
#     FET). Every board carries BOTH sets of parts; the links decide. DIRECT: R40, R41, R52 fitted. XFMR: R42, R43, R46, R48,
#     R51, R53, R54, R59 fitted (and the three direct links removed). R59 straps IO11 to GND: the firmware reads the board
#     type and refuses the wrong drive mode. New link R51 isolates the T1 secondary (net XS) from the transducer in direct
#     drive (0.23 mH across the bridge otherwise); the tuning cap C43 moved to the secondary side (XS - GND).
#   enable pin: EN_B (IO12) as before, 100k pull-down: the boost AND the doubler stop with it (per-burst gate, sleep).
#   noise: the doubler's switched node DBX is 3 mm of copper at the boost, 30 mm from the receiver; VDBL reaches the TUSS4470
#     only through R7 / C48 / C11 (10R + 2.3 uF, corner 7 kHz) and through D10 into the 2.2 uF VDRV cap; EN_B stops the
#     converter and the doubler together (idle rest, D207). Nothing new enters the receiver area except R52 / R53 (passive links).
BOARD_NAME = "sonar_pod_v10"
P["U4"]["pins"][18] = "VDRV_EXT"; P["U4"]["pins"][19] = "XFMR_ID"          # IO10 / IO11 (were spare test pads)
P["TP7"]["pins"] = {1: "VDRV_EXT"}; P["TP8"]["pins"] = {1: "XFMR_ID"}
P["TP7"]["value"] = "IO10"; P["TP8"]["value"] = "IO11"
# --- doubler ---
P["R4"].update(value="82k", lcsc="C23254", vals={}, desc="FB top: 82k / 3k -> 17.0 V (doubled to ~33.9 V on VDBL; worst case 35.5 V, TUSS4470 VPWR limit 36 V); with R54 in parallel 45k -> 9.6 V (xfmr centre tap). Basic parts")
P["R5"].update(value="3k", lcsc="C4211", desc="FB bottom 3k")
part("R54", "100k", R06, {1: "FB_B", 2: "VBOOST"}, (46.3, 37.6), 90, "C25803",
     "XFMR LINK: in parallel with R4 -> 9.6 V on VBOOST (transformer centre tap). NOT fitted in direct drive", fit=XF)
part("C50", "1uF 50V", C08, {1: "SW_B", 2: "DBX"}, (47.8, 46.95), 270, "C28323", "doubler flying cap (X7R 50 V), at the switch node", fixed=True)
part("D9A", "B5819W", SOD, {1: "DBX", 2: "VBOOST"}, (50.8, 48.0), 0, "C8598", "doubler diode 1: VBOOST -> DBX (1 A, 9 A surge: carries the inductor current while VDBL charges)", fixed=True)
part("D9B", "B5819W", SOD, {1: "VDBL", 2: "DBX"}, (47.1, 50.4), 0, "C8598", "doubler diode 2: DBX -> VDBL", fixed=True)
P["C47"].update(pins={1: "GND", 2: "VDBL"}, pos=(42.8, 50.3), rot=0, fixed=True, desc="VDBL (doubler out) 10 uF 50 V")
del P["C46"]     # its place is the VDBL trunk now (it runs down the east edge to the doubler)
for _r in ("R7", "R14", "TP4"): P[_r]["pins"][1] = "VDBL"
P["TP4"]["value"] = "VDBL"; P["TP4"]["desc"] = "scope: ~33.9 V (direct) / ~19 V (xfmr)"
P["R14"]["desc"] = "VDBL x 5.1/105.1 (33.9 V -> 1.64 V, 36 V -> 1.75 V); 100k + 5.1k, both already on the board"
P["R15"].update(value="5.1k", lcsc="C23186")
# --- external VDRV (33 V drive), top-right corner, next to the VDBL trunk ---
part("Q3", "BSS84", SOT, {1: "PG", 2: "VDBL", 3: "VDX"}, (47.4, 1.9), 0, "C8492", "P-FET 50 V: VDBL -> external VDRV feed (G S D = 1 2 3)")
part("Q4", "2N7002", SOT, {1: "VDRV_EXT", 2: "GND", 3: "NGD"}, (47.8, 5.6), 0, "C8545", "level shifter for Q3 (IO10 high = 33 V drive)")
R("R55", "100k", "PG", "VDBL", (51.0, 1.25), 0, "Q3 gate-source: off by default; with R56 200k VGS = -VDBL / 3 (-11.5 V, max 20)")
R("R56", "200k", "PG", "NGD", (51.0, 2.75), 0, "DIRECT LINK: Q3 gate divider bottom (VGS = VDBL / 3 = 11.5 V). NOT fitted in xfmr: the 34 V feed can then never reach the FET gates")
P["R56"].update(lcsc="C25811", fit=DD)
R("R57", "100k", "VDRV_EXT", "GND", (14.4, 27.3), 0, "IO10 pull-down: 20 V state at boot and in deep sleep")
part("D10", "BAV99", SOT, {1: "VDX", 2: "VDRV", 3: ""}, (51.5, 5.7), 0, "C2500", "two diodes in series: VDRV ~1.1 V under VPWR (datasheet: VPWR > VDRV + 0.3 V)", fixed=True)
R("R58", "100k", "VDRV", "GND", (44.5, 2.0), 270, "VDRV bleed (0.7 mA at 33 V, only while Q3 is on): empties C12 in 0.1 s so VDRV falls before VPWR at power-off")
P["R58"].update(value="47k", lcsc="C25819")
# --- links: transformer side ---
P["T1"]["pins"][4] = "XS"; P["T1"]["fit"] = None; del P["T1"]["fit"]            # T1 / Q1 / C44 / C49 / gate pull-downs on every board
for _r in ("Q1", "R44", "R45", "C44", "C49", "D7", "C43"): P[_r].pop("fit", None)
part("R51", "0R", R12, {1: "XA", 2: "XS"}, (47.7, 22.2), 270, "C17888",
     "XFMR LINK (1206): T1 secondary to the transducer. NOT fitted in direct drive", fixed=True, fit=XF)
P["C43"].update(pins={1: "XS", 2: "GND"}, pos=(45.3, 29.6), rot=270, fixed=True,
                desc="secondary tuning cap 1.2 nF C0G 630 V (0.23 mH + transducer 1.5 nF -> 199 kHz), on the T1 side of R51. A damping resistor (4.7k-22k 0805, D122) goes on top of it if the ring-down grows")
del P["R50"]
P["R8B"].update(value="1k", lcsc="C4410", vals={}, desc="RX series 1/2, 1k 1206 (200 V, Basic part): used in xfmr, bypassed by R52 in direct drive")
P["R8C"].update(value="1k", lcsc="C4410", vals={}, desc="RX series 2/2, 1k 1206")
part("R52", "0R", R12, {1: "XA", 2: "RIN1"}, (41.6, 22.45), 270, "C17888",
     "DIRECT LINK (1206): bypasses R8B + R8C. NOT fitted in xfmr", fixed=True, fit=DD)
P["D7"]["pins"][3] = "DCL"
part("R53", "0R", R06, {1: "RINP", 2: "DCL"}, (35.5, 21.65), 270, "C21189",
     "XFMR LINK: connects the receive clamp D7. NOT fitted in direct drive (it would short the direct drive)", fixed=True, fit=XF)
part("R59", "0R", R06, {1: "XFMR_ID", 2: "GND"}, (15.8, 28.6), 0, "C21189",
     "XFMR LINK: board-type strap on IO11 (fitted = transformer board)", fit=XF)
P["R40"]["desc"] = "DIRECT LINK A (1206). NOT fitted in xfmr"; P["R41"]["desc"] = "DIRECT LINK B. NOT fitted in xfmr"
for _r, _d in (("R42", "XFMR LINK: gate A"), ("R43", "XFMR LINK: gate B"), ("R46", "XFMR LINK: centre-tap feed 10R"), ("R48", "XFMR LINK: XB to GND")):
    P[_r]["desc"] = _d + ". NOT fitted in direct drive"
for _r in ("Q3", "Q4", "R55", "R56", "R58"): P[_r]["fixed"] = True
# 21 Nov: Frank reads the JLC photo of C2764087 as "pad, no socket". The listing says IPEX interface, the photo cannot be checked from
# here, so the board no longer depends on it: J6 is fitted by JLC on every LoRa build (Extended part, one more fee).
P["J6"].update(value="U.FL-R-SMT-1(80)", dnp=False, mfr="Hirose", mpn="U.FL-R-SMT-1(80)", desc="LoRa antenna socket (U.FL / IPEX-1), on the module's ANT pin: works whether or not the module has its own socket")
# JLC BOM matching: these two lines were not matched automatically on 21 Nov (Frank picked them by hand): full part number in the BOM
for _r in ("D1", "D4", "D5", "D9A", "D9B"): P[_r].update(mfr="Changjiang (CJ)", mpn="B5819W SL", jlc_comment="B5819W SL")
for _r in ("R8B", "R8C"): P[_r].update(mfr="UNI-ROYAL", mpn="1206W4F1001T5E", jlc_comment="1206W4F1001T5E 1k 1%")
HV_NETS = ["XA", "XS"]
VALUE_NOTE = {"R40": "0R (direct)", "R41": "0R (direct)", "R52": "0R (direct)", "R42": "10R (xfmr)", "R43": "10R (xfmr)",
              "R46": "10R (xfmr)", "R48": "0R (xfmr)", "R51": "0R (xfmr)", "R53": "0R (xfmr)", "R54": "100k (xfmr)", "R56": "200k (direct)", "R59": "0R (xfmr)"}
LINKS_DIRECT = ("R40", "R41", "R52", "R56"); LINKS_XFMR = ("R42", "R43", "R46", "R48", "R51", "R53", "R54", "R59")

# ======================= v1.1: one piece of the three-piece board (2026-11-28) ===========================================
# The copper of the routed v1.0 board is kept; src/eco_piece.py applies the changes below to it (positions from its json).
#   - One JLC build for every piece (DIRECT drive, 33 V switch working). Hand-soldered when needed: ESP32 (U4), LoRa
#     module (U5), transformer (T1), plug connectors.
#   - Transformer links are now SOLDER BRIDGES (SJxx, open): SJ42 SJ43 SJ46 SJ54 (their resistors R42 R43 R46 R54 are
#     fitted, R42 / R43 / R54 as 0402 inside the old 0603 outline) and SJ48 SJ53 SJ59 (were 0R parts). R51 (1206, +-110 V)
#     stays a part: reuse the R40 or R52 removed for the conversion.
#   - CFLT C17 (now 0402) returns to GND through R62 0R 0402: remove R62 and the carrier reaches VOUT / the ADS7042.
#   - OUT3 (zero-cross comparator, U1 pin 1) wired to ESP32 IO35 (pad 28; free on N4 / N8 / N16 / N8R2) and to the tab.
#   - Tab bus on In2 at the top edge, x = 2.4 + 1.6 k: VOUT ADC_CS EN_B VDRV_EXT TS_IO2 TS_IO1 SDO SDI SCLK NCS OUT3 VBUS.
import json as _json, os as _os
BOARD_NAME = "sonar_pod_v11"
_here = _os.path.dirname(_os.path.abspath(__file__))
_pj = _os.path.join(_here, "..", "work", "piece.json")          # written by eco_piece.py; a copy sits next to this file
_E = _json.load(open(_pj if _os.path.exists(_pj) else _os.path.join(_here, "piece.json")))
SJF = "SonarPod:SolderBridge_gap0.3"; R04 = "Resistor_SMD:R_0402_1005Metric"; C04 = "Capacitor_SMD:C_0402_1005Metric"
def _pl(ref): return (round(_E["placed"][ref][0], 3), round(_E["placed"][ref][1], 3)), _E["placed"][ref][2]
for _r in ("R48", "R53", "R59"): del P[_r]
for _ref, _pins, _d in (("SJ48", {1: "XB", 2: "GND"}, "XFMR BRIDGE: transducer low side XB to GND"),
                        ("SJ53", {1: "RINP", 2: "DCL"}, "XFMR BRIDGE: connects the receive clamp D7"),
                        ("SJ59", {1: "XFMR_ID", 2: "GND"}, "XFMR BRIDGE: board-type strap on IO11"),
                        ("SJ42", {1: "OUTA", 2: "GAX"}, "XFMR BRIDGE: OUTA to the gate resistor R42"),
                        ("SJ43", {1: "OUTB", 2: "GBX"}, "XFMR BRIDGE: OUTB to the gate resistor R43"),
                        ("SJ46", {1: "VBX46", 2: "VBOOST"}, "XFMR BRIDGE: boost output to R46 and the centre tap"),
                        ("SJ54", {1: "FBX", 2: "VBOOST"}, "XFMR BRIDGE: R54 across R4, boost 17.0 V -> 9.6 V")):
    _xy, _rot = _pl(_ref)
    part(_ref, "open bridge", SJF, _pins, _xy, _rot, "", _d + ". Solder blob = closed. Open on every board from JLC", dnp=True, fixed=True)
for _ref, _pins, _v, _l, _d in (("R42", {1: "GAX", 2: "GA"}, "10R", "C25077", "gate R A (0402), behind SJ42"),
                                ("R43", {1: "GBX", 2: "GB"}, "10R", "C25077", "gate R B (0402), behind SJ43"),
                                ("R54", {1: "FB_B", 2: "FBX"}, "100k", "C25741", "in parallel with R4 when SJ54 is closed (0402)")):
    _xy, _rot = _pl(_ref); P[_ref].pop("fit", None)
    P[_ref].update(fp=R04, pins=_pins, value=_v, lcsc=_l, desc=_d, pos=_xy, rot=_rot, fixed=True, dnp=False)
P["R46"].pop("fit", None); P["R46"]["pins"] = {1: "VBX46", 2: "VTX"}; P["R46"]["desc"] = "centre-tap feed 10R 0805, behind SJ46"
_xy, _rot = _pl("C17"); P["C17"].update(fp=C04, pins={1: "FLT", 2: "FLTX"}, lcsc="C1536", pos=_xy, rot=_rot, value="3.3nF",
                                        desc="CFLT 3.3 nF 0402 (FLT pin, internal 6.25k: 7.7 kHz), to GND through R62")
_xy, _rot = _pl("R62")
part("R62", "0R", R04, {1: "FLTX", 2: "GND"}, _xy, _rot, "C17168",
     "CARRIER LINK: fitted = normal envelope. Removed = CFLT out of circuit, the carrier passes to VOUT and the ADS7042 "
     "(a small 0402 capacitor may be soldered in its place)", fixed=True)
P["U1"]["pins"][1] = "OUT3"; P["U4"]["pins"][28] = "OUT3"
# fitting: one build. Direct links fitted, transformer link R51 and T1 not, LoRa support parts and its U.FL socket fitted
for _r in ("R40", "R41", "R52", "R56"): P[_r].pop("fit", None)
for _r in ("R51", "T1"): P[_r]["fit"] = set()
P["T1"]["handsolder"] = True; P["U5"]["handsolder"] = True
for _r in ("C36", "C37", "R29", "J6", "U5"): P[_r]["variant"] = None
VARIANTS = ("pod",); FOLDER = {"pod": "pod"}
def fitted(ref, var="pod"):
    p = P[ref]
    if "fit" in p: return bool(p["fit"]) and var in p["fit"]
    return not p.get("dnp")
def val(ref, var="pod"): return (P[ref]["value"], P[ref]["lcsc"])
VALUE_NOTE = {}
LINKS_DIRECT = ("R40", "R41", "R52", "R56"); LINKS_XFMR = ("SJ42", "SJ43", "SJ46", "SJ48", "SJ53", "SJ54", "SJ59", "R51")
TAB_SLOTS = _E["slots"]

# ======================= v1.2 piece: filter in the 3.3 V feed of the TUSS4470 (eco_v12.py) ==============================
# The TUSS4470 runs its receiver from VDD (11.5 mA typ; data sheet section 9 asks for a stable VDD, "LDO or other regulated source").
# Here VDD came straight from the TPS63020, which below about 100 mA of load is in power-save mode: its output steps between
# +2.5 % and +3.5 % (33 mV), recharged in microseconds every 0.1 to 0.3 ms. R63 4.7 ohm + C14 10 uF (about 7 uF at 3.3 V) is a
# low-pass at about 5 kHz: 32 dB less of it at 200 kHz. DC drop 54 mV typ, 61 mV max: worst case VDD 3.13 V (minimum 3.1 V).
# On the same branch, so on the new net TVDD too: the NCS pull-up R34 and ADS7042 pin 1.
BOARD_NAME = "sonar_pod_v12"
_pj2 = _os.path.join(_here, "..", "work", "piece_v12.json")
_E2 = _json.load(open(_pj2 if _os.path.exists(_pj2) else _os.path.join(_here, "piece_v12.json")))
part("R63", "4R7", R06, {1: "3V3", 2: "TVDD"}, (_E2["placed"]["R63"][0], _E2["placed"]["R63"][1]), _E2["placed"]["R63"][2], "C23164",
     "TUSS4470 VDD filter with C14 (5 kHz low-pass against the 3.3 V regulator's power-save ripple). A solder blob across it = as v1.1", fixed=True)
P["R63"].pop("fit", None)
P["U1"]["pins"][10] = "TVDD"; P["C13"]["pins"][1] = "TVDD"; P["C14"]["pins"][1] = "TVDD"; P["U8"]["pins"][1] = "TVDD"; P["R34"]["pins"][1] = "TVDD"
P["C14"].update(value="10uF", lcsc="C19702", desc="VDD filter capacitor, 10 uF 10 V X5R 0603 (with R63)")
P["C13"]["desc"] = "CVDD at pin 10 (behind R63)"; P["R34"]["desc"] = "TUSS4470 NCS pull-up (to the chip's own filtered supply)"
