# Server TODO

- [ ] Stall detection thresholds and the brisket recipe temperatures are in °F, but the status now
      carries `unit` and the firmware may report °C. Convert to °F (or skip these features) when
      `unit` is `C`.
- [ ] When the PWA connects, the history sent first has no probe labels (the database doesn't store
      them), so for up to 5 s the PWA shows "Probe N" until the next live status. Send the latest status
      from memory before the history, so the labels are right at once. (History rows carry `unit`.)
