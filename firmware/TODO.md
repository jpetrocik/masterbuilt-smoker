# Firmware TODO

The open firmware work is the review in `REVIEW.md`: each item there is decided one at a time, then
all of them are implemented together. Hardware facts and the divider design are in `NOTES.md`.

## Legacy command topic

- [ ] **Remove `smoker/<chipId>/command`** (`key=value`, and the legacy keys on the WebSocket) once the
  server publishes to `set/<key>`: `commands_enqueueLegacy()`, `MQTT_COMMAND_TOPIC` and its subscription.

## For later review

- **Tracked files in the build folder.** Two library config files under `.pio/` are tracked in git:
  `.pio/libdeps/esp32dev/TFT_eSPI/User_Setup.h` (added in `78ae9f8`, 2025-08-15) and
  `.pio/libdeps/esp32dev/lvgl/lv_conf.h` (added in `1466a35`, 2025-08-13). `pio run` changes or
  deletes them, so they show up as changes after every build. `.pio/` is PlatformIO's build
  folder. Check whether the build still needs them (`include/tft_setup.h` may have replaced
  `User_Setup.h`), then move what's needed into the project and stop tracking `.pio/`.
