# Simulator TODO

Gaps between the simulator and the firmware (fw/v2) that remain:

- Probe labels live in memory only; the firmware saves them on the device, so they survive a restart there.
- `smokerTemperature` is never `null`: a missing cabinet reading can't be simulated.
- `abort`, `abortReason`, `bootReason` and `resumed`, which the firmware publishes, are not published.
