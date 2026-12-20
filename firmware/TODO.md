# Firmware TODO

The open firmware work is the review in `REVIEW.md`: each item there is decided one at a time, then
all of them are implemented together. Hardware facts and the divider design are in `NOTES.md`.

## Legacy command topic

- [ ] **Remove `smoker/<chipId>/command`** (`key=value`, and the legacy keys on the WebSocket) once the
  server publishes to `set/<key>`: `commands_enqueueLegacy()`, `MQTT_COMMAND_TOPIC` and its subscription.

## Keypad and LCD menu

- [ ] **Read the enclosure keypad and add an LCD menu** for manual control without Wi-Fi.
  - Keys: Left, Right, Up, Down, Enter, on a resistor ladder from `J2` to `GPIO36` (ADC1). Map each ADC
    range to a key and debounce.
  - Measured 2026-12-19: the keypad has its own 2 kΩ pull-up (VCC–OUT); each key pulls OUT to GND through
    a resistor. The controller board (`pcb/v3`) has a fitted 10 kΩ pull-down `KB` → GND. Voltage at
    `GPIO36` with that pull-down:

    | Key | Voltage |
    |---|---|
    | Up (SW1) | ≈0 V |
    | Right (SW2) | 0.45 V |
    | Left (SW3) | 0.92 V |
    | Down (SW4) | 1.44 V |
    | Enter (SW5) | 2.19 V |
    | No key | 2.75 V |

  - Thresholds halfway between: 0.23, 0.69, 1.18, 1.82, 2.47 V. Read with `analogReadMilliVolts`
    (calibrated, 11 dB). The divider is ratiometric to the same 3.3 V, so supply variation cancels.
  - Keypad unplugged reads 0 V, the same as Up held: ignore a key that is already held at power-up.
  - Navigation: Left/Right/Up/Down move between items, Enter selects, then Up/Down set the value.
  - Items: smoker target, cook timer, start/stop, probe targets.
  - Works with or without Wi-Fi. The `home_assistant` branch depends on it (its `SPEC.md`, Dependencies).
  - A "Reset settings" menu item clears the stored Wi-Fi and broker settings and restarts into setup, like
    the BOOT-button long press. No key hold or key combination does it.
  - The LCD screens come from SquareLine Studio (`src/ui/`): add the menu there, not by hand.

## For later review

- **Tracked files in the build folder.** Two library config files under `.pio/` are tracked in git:
  `.pio/libdeps/esp32dev/TFT_eSPI/User_Setup.h` (added in `78ae9f8`, 2025-08-15) and
  `.pio/libdeps/esp32dev/lvgl/lv_conf.h` (added in `1466a35`, 2025-08-13). `pio run` changes or
  deletes them, so they show up as changes after every build. `.pio/` is PlatformIO's build
  folder. Check whether the build still needs them (`include/tft_setup.h` may have replaced
  `User_Setup.h`), then move what's needed into the project and stop tracking `.pio/`.
