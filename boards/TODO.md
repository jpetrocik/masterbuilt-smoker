# Boards TODO

Outstanding actions and notes for the two KiCad projects: the controller (`controller/Controller.kicad_pro`,
rev 3.0.0) and the power module (`power-module/PowerModule.kicad_pro`, rev 2.0.0, not built yet). Firmware
changes that follow from the boards are in `../firmware/TODO.md`.

The two boards must be used as a pair: controller rev 3.0.0 and later needs power module rev 2.0.0 and later
(the cable now carries +5V and the controller regulates 3.3 V). Don't connect an older controller to a
rev 2.0.0 power module.

## Both boards

- [ ] **Part numbers.** Fill in manufacturer and Digi-Key part numbers in each `bom.csv` (Digi-Key API keys are
  in the repo-root `.env`). Lines with a value and package in the Note column still need one.
- [ ] **Parts not on the schematics.** Add to the order (or as BOM-only lines):
  - External antenna for the ESP32-WROOM-32UE (U.FL connector, the module has no built-in antenna).
  - JST XHP housings and crimp contacts for the cables: XHP-4 ×2 (controller J3 ↔ power module J1),
    XHP-8 (TFT, J1), XHP-3 (keyboard, J2). The user's kit is sold as "2.54 mm" but is really XH 2.50 mm.
- [ ] **`bom.csv` is hand-maintained.** Update it whenever the schematic changes.
- [ ] **Assembly method.** Parts are mostly 0805, SOT-223, SOT-23 and through-hole, which hand-solder easily.
  The ADS1115 (VSSOP-10, 0.5 mm pitch) needs flux and drag soldering or reflow; the ESP32 module's centre
  ground pad needs reflow or hot air. If hand-soldering only, check for hand-solder footprint variants.
- [ ] **KiCad display.** F.Fab/B.Fab (and courtyards) are visible because every layer is switched on in the
  `.kicad_prl` files. Untick them in Appearance → Layers if the view is too busy; this doesn't affect the
  fabricated board.

## Controller (rev 3.0.0)

- [ ] **Review placement and routing** (user). The board may be enlarged if that helps.
- [x] **Reference designators** (2026-12-12). All visible silkscreen references standardized to `0.8 × 0.8 mm` / `0.15 mm` thick (board labels `PROBE 1–4` and `v3.0.0` at `1.0 × 1.0 mm` / `0.15 mm`, header/TP labels at `0.8 mm`), upright; 33 centred Top or Bottom of the
  courtyard at a 0.2 mm gap. Exceptions where Top/Bottom had no room: side or rotated (D1–D3 vertical on the right
  edge, R7/R11 vertical left of the LED resistors, U1, R14, J1, U2, R2, R3, R10, R12, TP1, TP4, TP6) and nearest
  free spot (J3, J5–J8 alike beside the top jack pad, C10, R5, R6, R13, R17, TP3). Re-run `tools/refplace.py` after
  placement changes; it changes reference fields only.
- [x] **TP1–TP6 placed and routed** (user, 2026-12-11). TP1–TP4 = P1–P4 (A1-1, A1-2, A1-3, A2-0), TP5 = CAB (A2-1),
  TP6 = REF (A2-2), TP7 = GND. References re-placed with `tools/refplace.py` (probe groups: capacitor above, series
  resistor below, pull-up above or beside).
- [x] **Review follow-ups (2026-12-11) applied:** J4 pin names (`3V3 TX RX GND`), J2 pin names (`OUT 3V3 GND`),
  J1 pin names (`BL CS DC RST SDA SCL 3V3 GND`), J3 pin names (`5V TEMP GND HEAT`); bottom-side copies removed.
  Pin labels 0.8 mm / 0.12 mm (J3 and J1 `RST` condensed to 0.58 mm wide to fit 2.5 mm pitch). Test points show
  their function (`P1–P4`, `CAB`, `REF`, `GND`) on the silkscreen; the TP references moved to F.Fab. `U4` tab has a
  3×2 grid of GND vias. The B.Cu GND pour covers the whole board. `tools/refplace.py` places the references and
  treats visible value labels as obstacles.
- [x] **Pre-fab review updates (2026-12-12):** `R17` `10k` → `4k7` (`GPIO5` reset pull-down), `R6` `100` → `1k`
  (blue LED brightness & BOM consolidation), `U4` BOM locked to `AP7361C-33E-13` (do not substitute `-33ER`),
  `"3V3 ONLY"` removed above `J4`, `J1` Pin 5 `"RS"` → `"RST"`, `"5V"`/`"SCL"`/`"C9"`/`TP3` nudged clear of
  pads/vias/courtyards, and `Controller.kicad_pro` rule floors restored (`min_clearance = 0.15 mm`,
  `min_silk_clearance = 0.1 mm`, `min_through_hole_diameter = 0.3 mm`).
- [ ] **Remaining DRC items (8).** The probe-jack (J5–J8) silkscreen outlines run off the board edge, where the
  jacks overhang it; the fab clips them. Harmless.
- **Teardrops are off (2026-12-11)** on every pad and via, and in the board-setup defaults, by choice: no real
  benefit on this board.
- **Track widths (2026-12-11).** Netclasses: Default 0.254 mm (signals), Supply 0.508 mm (+3V3, GND), Power
  0.762 mm (+5V and J3 pin 4 to F1). All vias 0.6/0.3 mm. Exceptions: +3V3 and GND necked to 0.254 mm (0.2 mm
  in a few spots) at the U1/U2 ADS1115 pins, where the tracks run at the 0.5 mm pin pitch; two +3V3 runs next
  to them stay 0.381 mm for clearance.
- [x] **PCBWay hole size (2026-12-12).** Bumped `U3` (`ESP32-WROOM-32UE`) 12 thermal via drills from `0.2 mm` to
  `0.3 mm` in both `smoker.pretty/ESP32-WROOM-32UE.kicad_mod` and `Controller.kicad_pcb`, and raised
  `min_through_hole_diameter` to `0.3 mm` (standard fab pricing, no small-drill surcharge).
- **Fabrication & bench notes (2026-12-12):**
  - Order **green solder mask** so `U1`/`U2` (`ADS1115`, `0.5 mm`-pitch VSSOP-10) retain `0.10 mm` solder-mask dams
    between pads (matte black/white/blue/red often gang-open the mask).
  - `J4` (UART) Pin 1 ties directly to `+3V3` (`U4` output): never connect a USB-UART adapter's `3V3` pin while
    `J3` (`+5V`) is powered, and note that a `50 mA` FTDI `3V3` LDO cannot power ESP32 Wi-Fi TX bursts.

## Power module (rev 2.0.0, draft)

- [ ] **Confirm the SM-PLG06-05 when it arrives.** The footprint (`power_module:Converter_ACDC_SM-PLG06-05_THT`)
  is drawn from the Amazon datasheet images in `power-module/datasheets/SM-PL06-05/`: AC L/N 5.08 mm apart on
  the left, V+/V− 7.62 mm apart on the right, 47 mm between the pin rows, 4 × 3.2 mm mounting holes,
  1.2 mm holes for the pins. Measure pin positions, pin diameter and hole positions and adjust if they differ.
- [ ] **PS1 mounting (decided).** Male 2.54 mm pin headers, short side soldered into the module, long side
  through the board: 1x03 with the middle pin pulled for AC L/N (5.08 mm) and 1x04 with the two middle pins
  pulled for V+/V− (7.62 mm). The footprint already fits (1.2 mm holes). Stack a second plastic spacer from
  spare pins to lift the module about 5 mm (one spacer leaves only about 1.5 mm between its bare mains solder
  joints and the board). Use 4 × M3 standoffs of the same height through the module's 3.2 mm holes so the
  screws carry the load. If the module arrives with pins fitted, desolder them first. Check the total height
  (module up to 18.5 mm plus about 5 mm) against the recess.
- [ ] **Mounting holes & bottom clearance.** `H1–H4` remain at the corners of the larger board (`55 × 60.3 mm`
  centre to centre; steel plate will need matching holes). `/HOT` is curved clear of `H4` (`R = 6.65 mm`,
  `> 3.5 mm` outside a `Ø 6.0 mm` M3 screw head). Use standoffs tall enough (`≥ 6–8 mm` with trimmed `B.Cu`
  mains leads, or add an insulating fishpaper/Kapton sheet) to keep bottom-side mains solder joints well clear
  of the grounded steel plate.
- [x] **Widen `+5V` and `GND` to `1.0 mm` (2026-12-12).** Both `+5V` and `GND` are now `1.0 mm` wide and
  re-routed clear of standard metal M3 standoffs around `PS1`'s mounting holes.
- [x] **Output parts from the datasheet (2026-12-12).** Updated `C1` to `100 µF 25 V` low-ESR radial electrolytic
  (`D6.3mm P2.50mm`), added `C2 = 1 µF 50 V X7R` (`0805` SMD), and added clamping TVS `D1 = SMBJ5.0A` (`SMB`).
- [ ] **Temperature.** The module is rated −30 to 70 °C and derates above 55 °C. It sits in a covered recess
  under the smoker; measure that recess with the smoker running. The load (about 1–2 W of 5 W) gives some
  margin.

### Notes

- Input fuse `F1` is a radial through-hole `TR5` `T500mA 250 VAC` time-lag fuse (`Littelfuse 372` series,
  `37205000001`, `5.08 mm` pitch), soldered directly (no socket).
- Heater current (about 6–7 A) flows `HOT1 ↔ HOT2` and `NEUTRAL1 ↔ NEUTRAL2` through solid copper pours on **both
  `F.Cu` and `B.Cu`**; 1 oz copper is plenty with double-sided pours and mechanically anchors the Faston tabs.
- The module's underside has bare mains joints and sits flat on the board (2.5 mm pins), so the footprint has
  a top-copper keep-out under its body and the mains tracks only pass under it for the last 2 mm into each pin.
- `PowerModule.kicad_dru` enforces `3 mm` mains-to-LV clearance, `2 mm` mains-to-board-edge clearance, and
  `4.9 mm` mains-to-`H*` mounting-hole clearance (`PowerModule.kicad_pro` global `min_copper_edge_clearance = 0.5 mm`).
- The board label is V2.0.0: renumbered from 1.3 (never built) because it is incompatible with older controllers.
