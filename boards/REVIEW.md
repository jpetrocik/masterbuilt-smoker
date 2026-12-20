# Pre-Fabrication Hardware & Firmware Compatibility Review

**Date:** 2026-12-11  
**Scope:**
- `boards/power-module` — **Smoker Power Module Rev 2.0.0** (`PowerModule.kicad_sch`, `PowerModule.kicad_pcb`, `bom.csv`)
- `boards/controller` — **MasterBuilt Smoker Controller Rev 3.0.0** (`Controller.kicad_sch`, `Controller.kicad_pcb`, `bom.csv`)
- `firmware/` — **ESP32 Firmware Compatibility** (`src/`, `platformio.ini`, `TODO.md`, `NOTES.md`)

**Workflow:** Review items one at a time (`Item 1` → `Item 16`). No schematic, PCB, BOM, or firmware files will be modified until all items have been reviewed. Skipped items remain `OPEN (SKIPPED)` so we can circle back.

## Summary Checklist

| # | ID | Board / Area | Severity | Title | Status |
|---|---|---|---|---|---|
| 1 | PM-1 | Power Module | **CRITICAL** | Unfused 120 VAC `/HOT` pour overlaps `H4` M3 mounting hardware & tight edge/NPTH rules | `DONE` |
| 2 | PM-2 | Power Module | **HIGH** | `F1` BOM lists Very-Fast Nano2 `453` as slow-blow + 50 A SMD mains breaking capacity | `DONE` |
| 3 | PM-3 | Power Module | **HIGH** | `C1 = 1000 µF` exceeds typical 5 W flyback capacitive load limit (`Co,max`) & missing `1 µF` ceramic | `DONE` |
| 4 | PM-4 | Power Module | **MEDIUM** | Schematic values `J6 = "SSR 1"` / `J8 = "SSR 2"` imply mains dead-short (mismatch with PCB `HOT2`/`NEUTRAL2`) | `DONE` |
| 5 | PM-5 | Power Module | **MEDIUM** | `/HOT` and `/NEUTRAL` 6–7 A pours are on `F.Cu` only (mirroring to `B.Cu` reinforces Faston tabs) | `DONE` |
| 6 | PM-6 | Power Module | **MEDIUM** | `PS1` M3 standoff overlaps `F.Cu` `GND` trace (`-0.90 mm`) & bottom-side mains pin clearance to steel plate | `DONE` |
| 7 | CTRL-1 | Controller | **HIGH** | Pre-fab check: Keyboard resistor ladder (`J2` → `GPIO36`) vs. ESP32 `ADC1` `2.45 V` linear ceiling | `DONE` |
| 8 | CTRL-2 | Controller | **HIGH** | BOM ordering trap on `U4`: specify `AP7361C-33E-13` (not reversed-pinout `AP7361C-33ER-13`) | `DONE` |
| 9 | CTRL-3 | Controller | **MEDIUM** | `GPIO5` (`HEAT`) reset pull-up vs. `R17 = 10 kΩ` (`0.60 V` at boot near `Q1` $V_{BE}$); consider `4.7 kΩ` | `DONE` |
| 10 | CTRL-4 | Controller | **LOW** | Blue LED `D1` series resistor `R6 = 100 Ω` (`~4 mA`) much brighter than Red/Amber LEDs (`1 kΩ`, `~1.3 mA`) | `DONE` |
| 11 | CTRL-5 | Controller | **LOW** | DRC `0.0 mm` silk/mask rule floors hiding minor silkscreen overlaps (`5V`, `SCL`, `3V3 ONLY`, `C9`, `RS`) & `TP3` courtyard | `DONE` |
| 12 | CTRL-6 | Controller | **LOW** | Fab & bench notes: `0.2 mm` thermal via drills on `U3`, green mask for `0.5 mm` VSSOP-10, `J4` `3V3` contention | `DONE` |
| 13 | SYS-1 | Cross-Board | **IMPORTANT** | `Controller J3` ↔ `PowerModule J1` cable must be wired `Pin 1 ↔ Pin 1` (off-the-shelf flat XH jumpers reverse `1↔4`) | `OPEN (SKIPPED)` |
| 14 | FW-1 | Firmware | **HIGH** | Negative `int16_t` `ADS1115` codes near `0 V` wrap around in unsigned math (breaks short-circuit fault check) | `REJECTED` |
| 15 | FW-2 | Firmware | **MEDIUM** | Millivolt integer truncation loses 3 bits (`8×`) of ADC resolution & risks `uint32_t` overflow with `Rs = 47 kΩ` | `REJECTED` |
| 16 | FW-3 | Firmware | **MEDIUM** | `TFT_eSPI` pin config lives in untracked `.pio/libdeps/.../User_Setup.h` instead of `platformio.ini` `build_flags` | `REJECTED` |
| 17 | CTRL-7 | Controller | **LOW** | Probe jack (`J5`–`J8`) ESD: is a TVS diode needed on the probe lines? | `DONE` |

---

## Detailed Review Items

### Item 1 (`PM-1`) — [CRITICAL] Unfused 120 VAC `/HOT` pour overlaps `H4` M3 mounting hardware & tight edge/NPTH rules
- **Status:** `DONE`
- **Location:** `boards/power-module/PowerModule.kicad_pcb`, `PowerModule.kicad_dru`, `PowerModule.kicad_pro`
- **Finding:**
  - `H4` (`MountingHole_3.2mm_M3`, bolted to the grounded steel plate) is at `(181.741, 142.084)` (hole left edge at `x = 180.141 mm`).
  - The unfused 120 VAC `/HOT` copper pour on `F.Cu` extends to `x = 179.841 mm` — only **`0.30 mm`** from the `H4` hole wall and **`1.10 mm` overlapped** underneath a standard `Ø 6.0 mm` M3 screw head / washer / standoff (`x = 178.741 mm`). Tightening metal M3 hardware can cut through solder mask and energize the smoker chassis or dead-short mains.
  - `PowerModule.kicad_dru` only enforces `3 mm` between copper nets (`A.NetName` vs `B.NetName`), so unplated NPTH mounting holes (`net = ""`) were only checked against `min_hole_clearance = 0.25 mm`.
  - `PowerModule.kicad_pro` also has `min_copper_edge_clearance: 0.025 mm` (`25 µm`); `/HOT` is currently `1.42 mm` from the bottom board edge.
- **Recommendation:**
  - Pull `/HOT` (and all mains copper) back **`≥ 3.0–4.0 mm` clear of M3 hardware heads/washers** (`≥ 6.5 mm` from `H1–H4` hole centers) and add keepout zones or `.kicad_dru` hole/edge clearance rules (`≥ 3 mm` from mains to mounting holes, `≥ 1.5–2.0 mm` from mains to `Edge.Cuts`, and `min_copper_edge_clearance ≥ 0.5 mm` globally).
- **Decision / Notes:** **Accepted (2026-12-11)** — Reshape the `/HOT` pour so it curves/chamfers around `H4` (e.g., via a `6.5 mm`-radius circular keepout / `4.9 mm` hole-clearance rule around `H1–H4`, giving `3.5 mm` clearance outside a `Ø 6.0 mm` M3 screw head while still reaching `F1` Pad 2 at `7.51 mm` and `J5` at `11.54 mm`). Also set global `min_copper_edge_clearance = 0.5 mm` and `.kicad_dru` mains-to-`Edge.Cuts` clearance `= 2.0 mm` (pulling `/HOT` bottom edge up ~`0.58 mm` from `144.18` to `143.60 mm`, still `1.27 mm` past `J5` pad).

---

### Item 2 (`PM-2`) — [HIGH] `F1` BOM lists Very-Fast Nano2 `453` as slow-blow + 50 A SMD mains breaking capacity
- **Status:** `DONE`
- **Location:** `boards/power-module/bom.csv` (line 4), `PowerModule.kicad_pcb` (`F1`), `boards/TODO.md` (line 83)
- **Finding:**
  - `bom.csv` specifies `F1` as `"T500mA 125VAC slow-blow, Littelfuse Nano2 453 series"`. Littelfuse **`451/453` is Very Fast-Acting (`F`)** with melting $I^2t = 0.0795\text{ A}^2\text{s}$, which risks nuisance blowing on `SM-PLG06-05` turn-on inrush (`5–10 A` peak). The Nano2 Slo-Blo (`T`) equivalent is **`452/454` (`0454.500`, $I^2t = 0.24\text{ A}^2\text{s}$)**.
  - Additionally, Nano2 `453/454` SMD fuses are rated for only **`50 A @ 125 VAC` interrupting capacity** with a `2.95 mm` pad gap on an unrestricted 120 VAC branch circuit (`200–1500 A` available fault current), and `F1` is the lone SMD component on an otherwise all-through-hole PCB.
- **Recommendation:**
  - Replace `F1` with a **`250 VAC` radial through-hole time-lag subminiature fuse** (`TE5` / `TR5` `T500mA 250VAC`, `5.08 mm` lead pitch, e.g., Littelfuse `372`/`392` or Schurter `MST 250`) or `5×20 mm` ceramic cartridge fuse (`215` series, `1500 A` breaking capacity). If keeping the existing SMD footprint, change the BOM part to **`0454.500` (`454` series Slo-Blo)**.
- **Decision / Notes:** **Accepted (2026-12-11)** — Replace `F1` with a radial through-hole `TR5` `T500mA 250VAC` time-lag fuse (Littelfuse `372` series, e.g. `37205000001`, `5.08 mm` pitch) soldered directly to the board without a `TR5` socket.

---

### Item 3 (`PM-3`) — [HIGH] `C1 = 1000 µF` exceeds typical 5 W flyback capacitive load limit & missing `1 µF` ceramic
- **Status:** `DONE`
- **Location:** `boards/power-module/PowerModule.kicad_sch`, `PowerModule.kicad_pcb`, `bom.csv` (`C1`)
- **Finding:**
  - `C1` is `1000 µF 25 V` (plus `110 µF` on the controller = `1,110 µF` total). Small 5 W isolated flyback AC-DC modules typically specify $C_{o,\max} \approx 470\text{–}680\text{ }\mu\text{F}$ (the `SM-PLG06-05` datasheet recommends `47 µF / 25 V` low-ESR electrolytic + `1 µF / 50 V` ceramic); excessive bulk capacitance can cause cold-start overcurrent hiccuping.
  - Note on `boards/TODO.md` TVS item: an `SMBJ7.0A` clamps up to `12.0 V` (breakdown `7.78–8.60 V`), which exceeds `U4` (`AP7361C-33E`) `6.5 V` abs max on the controller; `SMBJ5.0A` (`V_WM = 5.0 V`, `V_BR = 6.4–7.0 V`, `V_C = 9.2 V`) is a better fit if adding a transient clamp.
- **Recommendation:**
  - Reduce `C1` to **`100 µF` (or `47–100 µF`) 25 V low-ESR electrolytic** and add **`C2 = 1 µF 50 V` ceramic** across `PS1` output (plus optional `SMBJ5.0A` TVS).
- **Decision / Notes:** **Accepted (2026-12-11)** — Change `C1` to `100 µF 25 V` low-ESR radial electrolytic (`D6.3mm P2.50mm`), add `C2 = 1 µF 50 V X7R` (`0805` SMD) right at `PS1` output for low ESL, and add `D1 = SMBJ5.0A` (`DO-214AA` / `SMB` SMD unidirectional TVS) across `+5V` and `GND`.

---

### Item 4 (`PM-4`) — [MEDIUM] Schematic values `J6 = "SSR 1"` / `J8 = "SSR 2"` imply mains dead-short
- **Status:** `DONE`
- **Location:** `boards/power-module/PowerModule.kicad_sch` (`J5–J8`)
- **Finding:**
  - On `PowerModule.kicad_sch`, `J6` (connected to `/HOT`) has value `"SSR 1"` and `J8` (connected to `/NEUTRAL`) has value `"SSR 2"`. Literally wiring the SSR AC load terminals to `SSR 1` and `SSR 2` would short `HOT` to `NEUTRAL` when the SSR turns on.
  - `PowerModule.kicad_pcb` already uses the clearer names `HOT1`/`HOT2` (`J5`/`J6`) and `NEUTRAL1`/`NEUTRAL2` (`J7`/`J8`).
- **Recommendation:**
  - Update `J6` and `J8` values in `PowerModule.kicad_sch` to `"HOT2"` and `"NEUTRAL2"` to match the PCB silkscreen.
- **Decision / Notes:** **Accepted (2026-12-11)** — Rename `J6` to `"HOT2"` and `J8` to `"NEUTRAL2"` in `PowerModule.kicad_sch` to match `PowerModule.kicad_pcb`.

---

### Item 5 (`PM-5`) — [MEDIUM] `/HOT` and `/NEUTRAL` 6–7 A pours are on `F.Cu` only
- **Status:** `DONE`
- **Location:** `boards/power-module/PowerModule.kicad_pcb` (`J5–J8` copper zones)
- **Finding:**
  - The high-current (`6–7 A` heater) `/HOT` and `/NEUTRAL` zones are poured only on `F.Cu`.
- **Recommendation:**
  - Duplicate both zones onto `B.Cu` (keeping `3 mm` mains clearance and `H1–H4` clearance). Having solid copper pours on both sides halves trace resistance/heating and anchors the through-hole `6.35 mm` quick-connect tabs (`J5–J8`) against pad lifting when plugging/unplugging stiff Faston terminals.
- **Decision / Notes:** **Accepted (2026-12-11)** — Pour `/HOT` and `/NEUTRAL` on both `F.Cu` and `B.Cu` (subject to the same `H4` and edge clearances from Item 1).

---

### Item 6 (`PM-6`) — [MEDIUM] `PS1` M3 standoff overlaps `F.Cu` `GND` trace & bottom-side mains pin clearance
- **Status:** `DONE`
- **Location:** `boards/power-module/PowerModule.kicad_pcb` (`PS1`), `boards/power-module/bom.csv`
- **Finding:**
  - At `PS1`'s upper-left `3.2 mm` mounting hole `(131.64, 104.68)`, the `0.6 mm` `GND` trace runs `0.50 mm` from the hole edge (`-0.90 mm` overlap under a `Ø 6.0 mm` M3 standoff/nut), and at the lower-left hole `(131.64, 122.08)` the `+5V` trace is `0.10 mm` from a `Ø 6.0 mm` standoff.
  - Underneath the PCB (`B.Cu`), through-hole mains pins (`J5–J8` with `2.5 mm` pads, `PS1` `AC/L` & `AC/N`) protrude toward the grounded steel mounting plate.
- **Recommendation:**
  - Specify **nylon M3 standoffs/screws** for `PS1` in `bom.csv` AND re-route `GND`/`+5V` clear of the M3 standoff footprint (and widen `+5V`/`GND` to `1.0 mm` as noted in `boards/TODO.md`) when resolving the `40.64 × 40.64 mm` mounting-hole pattern. Confirm standoff height under `PowerModule.kicad_pcb` keeps trimmed `B.Cu` mains pins `≥ 4 mm` above the steel plate (or add an insulating fishpaper/kapton sheet beneath the PCB).
- **Decision / Notes:** **Accepted with adjustments (2026-12-11)** — Re-route `GND` and `+5V` clear of metal M3 standoff/screw hardware around `PS1`'s mounting holes and widen `+5V` and `GND` tracks to `1.0 mm`. Keep `H1–H4` board mounting holes at their current corner locations (`55 × 60.3 mm`). Do **not** specify nylon standoffs/screws (must be safe with standard metal M3 hardware). Note minimum board standoff height (`≥ 6–8 mm` with trimmed `B.Cu` mains leads) above the steel plate in `boards/TODO.md`.

---

### Item 7 (`CTRL-1`) — [HIGH] Pre-fab check: Keyboard resistor ladder (`J2` → `GPIO36`) vs. ESP32 `ADC1` `2.45 V` ceiling
- **Status:** `DONE`
- **Location:** `boards/controller/Controller.kicad_sch` (`J2`, `C12`, `R21`, `U3` Pin 4 `SENSOR_VP`), `firmware/TODO.md`
- **Finding:**
  - `J2` (`KEYBOARD`) feeds `GPIO36` (`ADC1_CH0`, input-only — Wi-Fi safe).
  - Per Espressif `ESP32-WROOM-32UE` Datasheet Table 11, `ADC1` at `11 dB` attenuation has an effective linear measurement range of **`150–2450 mV`** and saturates (`4095`) near `~2.8–3.1 V`.
  - The keypad has its own `2 kΩ` pull-up to `+3V3` (`J2` pin 2), confirmed by measurement (see Decision / Notes); the controller board has no pull-up or pull-down on `KB`. With no key pressed `KB` sits at `3.3 V` and saturates at `4095` (fine for "no key"), **but** any key resistance $> 5.8\text{ k}\Omega$ puts $V_{\text{KB}} > 2.45\text{ V}$, where readings compress or saturate. With the keypad unplugged `KB` floats.
- **Recommendation:**
  - Measure the Masterbuilt keyboard's per-key resistances before ordering the Controller PCB. If all pressed keys produce $< 2.4\text{ V}$, no hardware change is needed; if any pressed key exceeds `2.45 V`, add an `0805` pull-down resistor footprint from `KB` to `GND` (can always be left DNP if not needed).
- **Decision / Notes:** **Accepted: fit a `10 kΩ` pull-down (2026-12-19)**
  - Measured 2026-12-19 on the Masterbuilt keypad: `VCC`–`OUT` `2 kΩ` (the keypad's own pull-up); `OUT`–`GND` open with no key. Per key, `OUT`–`GND`: `SW1` ≈0 (`0.15 kΩ`, meter leads), `SW2` `0.33 kΩ`, `SW3` `0.84 kΩ`, `SW4` `1.83 kΩ`, `SW5` `6.52 kΩ`.
  - Key map: `SW1` Up, `SW2` Right, `SW3` Left, `SW4` Down, `SW5` Enter.
  - Without a pull-down, Enter (`SW5`) reads `2.53 V`, just above `ADC1`'s `2.45 V` linear limit, and `KB` floats with the keypad unplugged.
  - Decision: fit a `10 kΩ` `0805` pull-down `R21` from `KB` to `GND` (next to `C12`, fitted, not DNP). Resulting voltages at `GPIO36`: Up ≈`0 V`, Right `0.45 V`, Left `0.92 V`, Down `1.44 V`, Enter `2.19 V`, no key `2.75 V`, keypad unplugged `0 V` (reads as Up).

---

### Item 8 (`CTRL-2`) — [HIGH] BOM ordering trap on `U4`: `AP7361C-33E-13` vs. `AP7361C-33ER-13`
- **Status:** `DONE`
- **Location:** `boards/controller/bom.csv` (line 19, `U4`)
- **Finding:**
  - `Controller.kicad_sch` and `Controller.kicad_pcb` wire `U4` (`SOT-223-3_TabPin2`) for standard `AP7361C-33E` pinout: `Pin 1 = IN (+5V)`, `Pin 2 / Tab = GND`, `Pin 3 = OUT (+3V3)`.
  - Diodes Inc. also sells `AP7361C-33ER-13` ("R" = Reversed SOT-223R: `Pin 1 = GND, Pin 2 / Tab = OUT, Pin 3 = IN`), which is an easy one-letter ordering mistake that dead-shorts power to ground.
- **Recommendation:**
  - Specify full MPN **`AP7361C-33E-13`** in `boards/controller/bom.csv` with an explicit note: `"Do NOT substitute -33ER reversed pinout"`.
- **Decision / Notes:** **Accepted (2026-12-11)** — Update `U4` in `boards/controller/bom.csv` to `AP7361C-33E-13` with explicit note not to substitute `-33ER`.

---

### Item 9 (`CTRL-3`) — [MEDIUM] `GPIO5` (`HEAT`) reset pull-up vs. `R17 = 10 kΩ` (`0.60 V` at boot)
- **Status:** `DONE`
- **Location:** `boards/controller/Controller.kicad_sch` & `bom.csv` (`R17`, `Q1`, `U3` Pin 29 `IO5`)
- **Finding:**
  - `GPIO5` is an ESP32 strapping pin with an internal `~45 kΩ` pull-up during reset. With `R17 = 10 kΩ` to `GND`, `HEAT` sits at $3.3 \times \frac{10}{45+10} = 0.60\text{ V}$ while in reset or before `pinMode(HEAT_PIN, OUTPUT)` executes — close to `Q1` (`MMBT3904`) turn-on $V_{BE}$ at elevated temperatures ($\sim 0.52\text{ V}$ at $65^\circ\text{C}$).
- **Recommendation:**
  - Change `R17` value from `10 kΩ` to **`4.7 kΩ`** (BOM/schematic value change only, same `0805` footprint), lowering reset voltage on `HEAT` to `0.31 V` so `Q1` stays firmly off across all temperatures.
- **Decision / Notes:** **Accepted (2026-12-11)** — Change `R17` from `10k` to `4k7` in schematic, PCB value property, and `bom.csv`.

---

### Item 10 (`CTRL-4`) — [LOW] Blue LED `D1` resistor `R6 = 100 Ω` brightness vs. `D2`/`D3` (`1 kΩ`)
- **Status:** `DONE`
- **Location:** `boards/controller/Controller.kicad_sch` & `bom.csv` (`R6`, `D1`)
- **Finding:**
  - `D1` (Blue 0805 LED on `IO2`) uses `R6 = 100 Ω` (`~4 mA`), whereas `D2` (Red `POWER`) and `D3` (Amber `HEAT`) use `1 kΩ` (`~1.3–1.4 mA`). Modern high-efficiency blue InGaN LEDs at `4 mA` are typically blinding compared to red/amber at `1.3 mA`. (`D1` to `GND` on `IO2` is safe for ESP32 UART download strapping.)
- **Recommendation:**
  - Consider changing `R6` from `100 Ω` to **`1 kΩ` (or `1 kΩ–2.2 kΩ`)** in schematic/BOM (`0805` value change only; `1 kΩ` also consolidates one BOM line!).
- **Decision / Notes:** **Accepted (2026-12-11)** — Change `R6` from `100` to `1k` in schematic, PCB value property, and `bom.csv` (consolidating the `100 Ω` BOM line into `1k, 0805`).

---

### Item 11 (`CTRL-5`) — [LOW] DRC `0.0 mm` silk/mask rule floors hiding minor silkscreen overlaps & `TP3` courtyard
- **Status:** `DONE`
- **Location:** `boards/controller/Controller.kicad_pro`, `Controller.kicad_pcb`
- **Finding:**
  - `Controller.kicad_pro` sets `min_clearance: 0.0`, `min_silk_clearance: 0.0`, and `solder_mask_to_copper_clearance: 0.0` (copper clearances are still properly enforced at `0.2 mm` via netclasses).
  - Because `min_silk_clearance` is `0.0`, DRC does not report several minor `F.SilkS` overlaps:
    1. `"5V"` pin label under `J3` slightly overlaps `SW1` Pad 1 `F.Mask` opening.
    2. `"SCL"` pin label under `J1` slightly overlaps `C9` Pad 1 `F.Mask` opening.
    3. `"3V3 ONLY"` slightly touches the top edges of `"TX"`, `"RX"`, `"GND"` above `J4`.
    4. `"C9"` reference sits over a via so the `"C"` looks like `"G9"`/`"69"`.
    5. `J1` Pin 5 (`RST`) is labeled `"RS"` on silkscreen (`RS` can be confused with LCD Register Select / `DC`; `"RST"` or `"RES"` is clearer).
  - `TP3` courtyard slightly overlaps `R1` (`0.061 mm`) and `R14` (`0.053 mm`), with ample physical copper clearance.
- **Recommendation:**
  - Optional cosmetic cleanup before Gerber export: nudge `"5V"`, `"SCL"`, `"3V3 ONLY"`, `"C9"`, and `TP3` slightly, rename `"RS"` → `"RST"` if it fits `2.5 mm` pitch, and restore sensible rule floors (`min_clearance: 0.15`, `min_silk_clearance: 0.1`).
- **Decision / Notes:** **Accepted with adjustment (2026-12-11)** — Remove `"3V3 ONLY"` text above `J4` (leaving `"3V3 TX RX GND"`), nudge `"5V"`, `"SCL"`, `"C9"`, and `TP3` clear of pads/vias/courtyards, rename `J1` Pin 5 silkscreen `"RS"` → `"RST"`, and restore `min_clearance: 0.15 mm` and `min_silk_clearance: 0.1 mm` in `Controller.kicad_pro`.

---

### Item 12 (`CTRL-6`) — [LOW] Fabrication quote & bench bring-up notes (`0.2 mm` drills, solder mask color, `J4` `3V3`)
- **Status:** `DONE`
- **Location:** `boards/controller/Controller.kicad_pcb` (`U3`, `U1/U2`, `J4`), `boards/TODO.md`
- **Finding:**
  - `U3` (`ESP32-WROOM-32UE`) thermal pad uses `0.2 mm` via drills (`0.6 mm` pad). Some fabs (e.g., PCBWay standard vs. advanced, or surcharge below `0.3 mm`) charge extra for `< 0.3 mm` drills, whereas JLCPCB includes `0.2 mm` on multi-layer or small surcharge on 2-layer; `0.3 mm` drills in `0.6 mm` thermal pads also work cleanly if a fab charges extra for `0.2 mm`.
  - `U1`/`U2` (`ADS1115` `0.5 mm`-pitch VSSOP-10) have `0.20 mm` copper gaps (`~0.10 mm` solder mask web after fab mask expansion); **green solder mask** reliably holds `0.10 mm` dams, whereas matte black/white/blue/red often require `0.12–0.15 mm` and get gang-opened.
  - `J4` (UART) Pin 1 ties directly to `+3V3` (`U4` output): never connect a USB-UART adapter's `3V3` pin while `J3` (`+5V`) is powered, and note that a `50 mA` FTDI internal `3V3` LDO cannot power ESP32 Wi-Fi TX bursts (`~380 mA` peak) on its own.
- **Recommendation:**
  - Check fab quote for `0.2 mm` drill pricing (or bump `U3` thermal drills to `0.3 mm` if surcharged), order green solder mask (or expect gang-mask on `U1/U2` for other colors), and leave `J4` Pin 1 disconnected when powering via `J3`.
- **Decision / Notes:** **Accepted — Option A (2026-12-11)** — Bump `U3`'s 13 thermal via drills in `smoker.pretty/ESP32-WROOM-32UE.kicad_mod` and `Controller.kicad_pcb` from `0.2 mm` to `0.3 mm` (and set `min_through_hole_diameter: 0.3 mm`), plus document green solder mask & `J4` `3V3` notes in `boards/TODO.md`.

---

### Item 13 (`SYS-1`) — [IMPORTANT] Cross-board `J3 ↔ J1` cable orientation (`Pin 1 ↔ Pin 1` vs. flat ribbon reversal)
- **Status:** `OPEN (SKIPPED)`
- **Location:** `boards/controller/Controller.kicad_pcb` (`J3`), `boards/power-module/PowerModule.kicad_pcb` (`J1`), `boards/TODO.md`
- **Finding:**
  - Both `Controller J3` and `PowerModule J1` map `Pin 1 = HEAT`, `Pin 2 = GND`, `Pin 3 = TEMP`, `Pin 4 = +5V` on vertical `B4B-XH-A` headers.
  - Pre-made flat double-ended JST-XH cables (crimped with both `XHP-4` latch faces on the same side of a flat ribbon) mirror end-to-end (`Pin 1 ↔ Pin 4`, `Pin 2 ↔ Pin 3`), which would connect `+5V` into `Q1` (`HEAT_OUT`) and short `+5V` to `GND` when `HEAT` turns on.
- **Recommendation:**
  - Add an explicit wiring warning to `boards/TODO.md` (or cable build note): crimp/verify the `XHP-4` cable **1-to-1 (`Pin 1` triangle ↔ `Pin 1` triangle)** with discrete color-coded wires (or opposing housing orientations on flat ribbon) and continuity-check before first power-up. (Alternatively, reversing the pin order `1..4` on one of the two PCBs would allow straight-flat pre-made JST-XH ribbon jumpers — worth deciding before fab!)
- **Decision / Notes:** _Skipped for now — user will confirm pin order against the existing functioning prototype; kept open to circle back later._

---

### Item 14 (`FW-1`) — [HIGH] Negative `int16_t` `ADS1115` codes near `0 V` wrap around in unsigned math
- **Status:** `REJECTED`
- **Location:** `firmware/src/main.cpp` (lines 126–135), `firmware/TODO.md`
- **Finding:**
  - Per TI `ADS1115` datasheet Section 7.5.4, single-ended measurements near `0 V` (e.g., a shorted thermistor) can return slightly negative `int16_t` values (`-1` to `-3` LSB) due to offset error.
  - `main.cpp` computes `voltage = reading * 125000ul / 1000000;`, which promotes a negative `int16_t` to `unsigned long` (`~4.29e9`) and wraps to a non-zero voltage instead of catching a shorted-sensor fault.
- **Recommendation:**
  - Add to `firmware/TODO.md` (and fix during firmware update): clamp/check raw `int16_t reading` before unsigned math and treat `reading <= SHORT_FAULT_COUNTS` or `reading >= vcc_reading - OPEN_FAULT_COUNTS` as a sensor fault (disabling `HEAT_PIN`).
- **Decision / Notes:** **Rejected (2026-12-11)** — Firmware review will be handled separately.

---

### Item 15 (`FW-2`) — [MEDIUM] Millivolt integer truncation loses 3 bits (`8×`) of ADC resolution & risks `uint32_t` overflow
- **Status:** `REJECTED`
- **Location:** `firmware/src/main.cpp` (lines 74–93, 128–140), `firmware/TODO.md`
- **Finding:**
  - Converting `ADS1115` raw counts (`0.125 mV/LSB`) to integer millivolts (`1 mV/step`) before `readADC_Avg()` throws away `3 bits` (`8×`) of ADC resolution, and scaling `Rs = 47000` in integer microvolt/millivolt formulas risks `uint32_t` overflow at `45 °F` (`Rt ≈ 340 kΩ`).
- **Recommendation:**
  - Average raw clamped counts (or float voltages) and compute ratiometric resistance directly in `float`/`double` from counts (`Rt = Rs * avg_count / (vcc_count - avg_count)`), preserving full 16-bit resolution with zero overflow risk.
- **Decision / Notes:** **Rejected (2026-12-11)** — Firmware review will be handled separately.

---

### Item 16 (`FW-3`) — [MEDIUM] `TFT_eSPI` pin config lives in untracked `.pio/libdeps` instead of `platformio.ini`
- **Status:** `REJECTED`
- **Location:** `firmware/platformio.ini`, `.pio/libdeps/esp32dev/TFT_eSPI/User_Setup.h`, `firmware/TODO.md`
- **Finding:**
  - All `TFT_eSPI` hardware definitions (`ST7735_DRIVER`, `TFT_MOSI=23`, `TFT_SCLK=18`, `TFT_CS=15`, `TFT_DC=13`, and outdated `TFT_RST=12`) currently reside only inside `.pio/libdeps/esp32dev/TFT_eSPI/User_Setup.h`, which is gitignored and wiped by `pio pkg update` or clean checkouts.
- **Recommendation:**
  - Move the complete `TFT_eSPI` configuration into `build_flags` in `firmware/platformio.ini` (`-DUSER_SETUP_LOADED=1`, `-DST7735_DRIVER=1`, `-DTFT_MOSI=23`, `-DTFT_SCLK=18`, `-DTFT_CS=15`, `-DTFT_DC=13`, `-DTFT_RST=14`, `-DTFT_BL=27`, `-DTFT_MISO=-1`, `-DTFT_BACKLIGHT_ON=HIGH`, fonts, and SPI clock).
- **Decision / Notes:** **Rejected (2026-12-11)** — Firmware review will be handled separately.

---

### Item 17 (`CTRL-7`) — [LOW] Probe jack (`J5`–`J8`) ESD: is a TVS diode needed on the probe lines?
- **Status:** `DONE`
- **Location:** `boards/controller/Controller.kicad_sch`, `Controller.kicad_pcb` (`J5`–`J8`, `C2`–`C5`, `R13`–`R16`)
- **Finding:**
  - Front end per probe (`J5` shown): `J5` tip ── `R3 47k` to `+3V3` ── `C3 100 nF 50 V X7R` to `GND` ── `R16 1k` ── `U1` `AIN0` (`ADS1115`). The `100 nF` capacitor sits at the jack, ahead of the `1 kΩ` series resistor (`J6`: `C4`/`R15`, `J7`: `C5`/`R14`, `J8`: `C2`/`R13`).
  - IEC 61000-4-2 contact `8 kV` (`150 pF`, $Q = 1.2\text{ µC}$) into `100 nF` raises the node by at most $\approx 12\text{ V}$; the `1 kΩ` then limits current into the `ADS1115` internal clamps to $\approx (12 - 3.6)\text{ V} / 1\text{ kΩ} \approx 8\text{ mA}$, within its `10 mA` input-current limit. Air `15 kV` gives $\approx 22\text{ V}$ / `~19 mA` briefly, which is past the limit but short and unlikely, since it needs a zap to the plug or tip while it is out of the jack.
  - A TVS costs accuracy: the node is high impedance (`47 kΩ` against a thermistor of hundreds of kΩ when cold). A typical `3.3 V`-standoff ESD diode leaks up to `1 µA`, which is `~40 mV` of error and several °F.
  - A TVS would not help with mains contact from a damaged probe cable; the isolated supply covers that case.
- **Recommendation:**
  - No TVS. Keep `C2`–`C5` at `100 nF 50 V` next to their jacks, with each capacitor's `GND` pad and the jack sleeve going straight into the `GND` pour.
  - Optional fallback if more margin is wanted: a low-leakage unidirectional ESD diode with **`5 V` standoff** (nA-range leakage at `3.3 V`, e.g. `≤ 50 nA`, `< 1 pF`) at the jack, in parallel with the capacitor.
- **Decision / Notes:** **Not needed (2026-12-14)**: the `100 nF` at the jack plus the `1 kΩ` series resistor is enough. No schematic, BOM, or firmware change.
