# Boards notes

Notes for the two KiCad projects: the controller (`controller/Controller.kicad_pro`, rev 3.0.0) and the power
module (`power-module/PowerModule.kicad_pro`, rev 2.0.0, not built yet).

The two boards must be used as a pair: controller rev 3.0.0 and later needs power module rev 2.0.0 and later
(the cable now carries +5V and the controller regulates 3.3 V). Don't connect an older controller to a
rev 2.0.0 power module.

## Both boards

- **`bom.csv` is hand-maintained.** Update it whenever the schematic changes.
- **Assembly method.** Parts are mostly 0805, SOT-223, SOT-23 and through-hole, which hand-solder easily.
  The ADS1115 (VSSOP-10, 0.5 mm pitch) needs flux and drag soldering or reflow; the ESP32 module's centre
  ground pad needs reflow or hot air. Assembled at home by reflow and hot air (decided 2026-12-19); the
  footprints stay as they are.

## Controller (rev 3.0.0)

- **Remaining DRC items (8).** The 8 expected `silk_edge_clearance` DRC warnings: the probe-jack (J5–J8)
  silkscreen outlines run off the board edge, where the jacks overhang it; the fab clips them. Harmless.
- **Teardrops are off (2026-12-11)** on every pad and via, and in the board-setup defaults, by choice: no real
  benefit on this board.
- **Track widths (2026-12-11).** Netclasses: Default 0.254 mm (signals), Supply 0.508 mm (+3V3, GND), Power
  0.762 mm (+5V and J3 pin 4 to F1). All vias 0.6/0.3 mm. Exceptions: +3V3 and GND necked to 0.254 mm (0.2 mm
  in a few spots) at the U1/U2 ADS1115 pins, where the tracks run at the 0.5 mm pin pitch; two +3V3 runs next
  to them stay 0.381 mm for clearance.
- **Fabrication & bench notes (2026-12-12):**
  - Order **green solder mask** so `U1`/`U2` (`ADS1115`, `0.5 mm`-pitch VSSOP-10) retain `0.10 mm` solder-mask dams
    between pads (matte black/white/blue/red often gang-open the mask).
  - `J4` (UART) Pin 1 ties directly to `+3V3` (`U4` output): never connect a USB-UART adapter's `3V3` pin while
    `J3` (`+5V`) is powered, and note that a `50 mA` FTDI `3V3` LDO cannot power ESP32 Wi-Fi TX bursts.

## Power module (rev 2.0.0)

- **PS1 mounting (decided).** Male 2.54 mm pin headers, short side soldered into the module, long side
  through the board: 1x03 with the middle pin pulled for AC L/N (5.08 mm) and 1x04 with the two middle pins
  pulled for V+/V− (7.62 mm). The footprint already fits (1.2 mm holes). Stack a second plastic spacer from
  spare pins to lift the module about 5 mm (one spacer leaves only about 1.5 mm between its bare mains solder
  joints and the board). Use 4 × M3 standoffs of the same height through the module's 3.2 mm holes so the
  screws carry the load. If the module arrives with pins fitted, desolder them first.
- **Mounting holes & bottom clearance.** `H1–H4` remain at the corners of the larger board (`55 × 60.3 mm`
  centre to centre; steel plate will need matching holes). `/HOT` is curved clear of `H4` (`R = 6.65 mm`,
  `> 3.5 mm` outside a `Ø 6.0 mm` M3 screw head). Use standoffs tall enough (`≥ 6–8 mm` with trimmed `B.Cu`
  mains leads, or add an insulating fishpaper/Kapton sheet) to keep bottom-side mains solder joints well clear
  of the grounded steel plate.
- **Temperature.** The module is rated −30 to 70 °C and derates above 55 °C. It sits in a covered recess
  under the smoker; measure that recess with the smoker running. The load (about 1–2 W of 5 W) gives some
  margin.
- Input fuse `F1` is a radial through-hole `TR5` `T500mA 250 VAC` time-lag fuse (`Littelfuse 372` series,
  `37205000001`, `5.08 mm` pitch), soldered directly (no socket).
- Heater current (about 6–7 A) flows `HOT1 ↔ HOT2` and `NEUTRAL1 ↔ NEUTRAL2` through solid copper pours on **both
  `F.Cu` and `B.Cu`**; 1 oz copper is plenty with double-sided pours and mechanically anchors the Faston tabs.
- The module's underside has bare mains joints and sits flat on the board (2.5 mm pins), so the footprint has
  a top-copper keep-out under its body and the mains tracks only pass under it for the last 2 mm into each pin.
- `PowerModule.kicad_dru` enforces `3 mm` mains-to-LV clearance, `2 mm` mains-to-board-edge clearance, and
  `4.9 mm` mains-to-`H*` mounting-hole clearance (`PowerModule.kicad_pro` global `min_copper_edge_clearance = 0.5 mm`).
- The board label is V2.0.0: renumbered from 1.3 (never built) because it is incompatible with older controllers.
