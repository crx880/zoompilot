# RAM 1500 (DT) lateral A/B and TJA/EPS audit

## Lateral A/B controls (inside existing safety caps)

`chrysler.h` steering limits remain unchanged: `max_torque=350`, `max_rate_up=6`,
`max_rate_down=6`, `max_rt_delta=112`, `max_torque_error=80`. `values.py` keeps
`STEER_MAX=350`.

Reversible parameters for a test drive:

- `RamDtSteerActuatorDelay`: default `0.16` s; sweep candidates `0.14`, `0.16`, `0.18`,
  baseline `0.20` s.
- `RamDtMaxLatAccel`: default `2.0`; sweep candidates `1.8`, `2.0`, `2.2`.
- `TorqueParamsOverrideEnabled=1` plus `TorqueParamsOverrideLatAccelFactor` and
  `TorqueParamsOverrideFriction` (requires `EnforceTorqueControl=1` to take effect):
  candidate LAF `1.85 / 2.0 / 2.15`, friction `0.05 / 0.08 / 0.12`.
- `NeuralNetworkLateralControl`: `0` off, `1` on for the NNLC A/B drive.

Example A/B sequence:

```bash
param set RamDtSteerActuatorDelay 0.16
param set NeuralNetworkLateralControl 0
# restart openpilot, drive the 20-35 mph curves, save route
param set NeuralNetworkLateralControl 1
# restart openpilot, repeat the same curves
param set RamDtSteerActuatorDelay 0.20
# restart openpilot for the baseline delay
```

The current `override.toml` RAM DT entry remains `[2.0, 2.0, 0.05]` until a steady-state
fit selects a replacement; the candidate grid above is a within-caps sweep, not a claim
that those values are already fitted.

## DASM/EPS read-only diagnostics

`tools/scripts/car/chrysler_read_only_diag.py` reads DTCs and standard identifiers from
the RAM DT DASM/fwdRadar (`0x753`) and EPS (`0x75a`) with response offset `-0x280` on
bus 0. It requires the SGW bypass and `pandad` stopped; it is read-only unless
`--clear-dtc` is explicitly passed. Default DIDs are `F187`, `F188`, `F189`, `F191`,
`F132`, and `F194`.

## Signal/precondition audit

- `LKAS_COMMAND` (`0xA6`, 8 bytes, bus 0):
  - `STEERING_TORQUE` 10|11@0+ (1, -1024)
  - `LKAS_CONTROL_BIT` 24|3@1+; DBC values: `0=IDLE`, `1=HAS`, `2=LKAS`, `3=ABSD`,
    `4=TJA`, `7=SNA`
  - `DASM_FAULT` 51|1@0+, `COUNTER` 55|4@0+, `CHECKSUM` 63|8@0+
- Current openpilot behavior:
  - `chryslercan.create_lkas_command` sends `2` for RAM cars.
  - `chrysler.h` derives `steer_req` only from `(data[3] & 0x7U) == 2U`;
    `LKAS_CONTROL_BIT` `3`/`4` therefore produce a steer-request mismatch if torque is
    nonzero and are rejected by `steer_torque_cmd_checks`. Supporting `3` or `4` needs an
    explicit safety change and validation, not a car-side-only change.
- `EPS_3` (`0xA4`, 8 bytes): `DASM_FAULT` 34|1@0+, `Driver_Override` 35|1@0+,
  `Activation_Status` 48|3@1+, `Hands_on_Wheel` 51|1@0+, counter/checksum. The verified
  route data shows `Activation_Status` dropping `2 -> 0` at 2.70-2.76 m/s and returning
  `0 -> 2` at 2.78-2.83 m/s with `DASM_FAULT=0` and `Driver_Override=0`, which points to
  an EPS-firmware speed cutout rather than an openpilot/panda decision.
- `DAS_3` (`0x99`): `ACC_AVAILABLE` bit 20, `ACC_ACTIVE` bit 21, `ACC_STANDSTILL` bit 5,
  `ACC_GO` bit 6, `ACC_DECEL_REQ` bits 36..38, `ACC_DECEL` bits 19..30; `DAS_4` (`0xE8`)
  has `ACC_STATE` bits 38..40 and `ACC_FAULTED` bit 50; `DAS_5` (`0x271` after RAM
  remap) has `WHEEL_TORQUE_REQUEST` and `WHEEL_TORQUE_REQUEST_ACTIVE`; `DAS_6` (`0xFA`)
  has the LKAS HUD/disabled fields.
- To evaluate factory TJA/ABSD, log at full rate from a factory-TJA vehicle: complete
  `LKAS_COMMAND` (`0xA6`) frames with `LKAS_CONTROL_BIT=4` (and `3` if available),
  `EPS_3` (`0xA4`) `Activation_Status`/`Hands_on_Wheel`/`Driver_Override`/`DASM_FAULT`,
  `DAS_3`, `DAS_4`, `DAS_5`, `DAS_6`, `ESP_1` `ACC_Engaged`/`ACC_Enabled`, plus any
  TJA/HAS status, handshake counters, or additional low-speed enable frames that are not
  present in the current RAM DT DBC. No such TJA-specific handshake/status signal is
  currently modeled in `chrysler_ram_dt.dbc`.

## What comma 4 alone can and cannot do

- If this EPS firmware exposes/supports `LKAS_CONTROL_BIT=4` and accepts low-speed torque
  below the observed ~2.7 m/s cutout, comma 4 could eventually request it over CAN only
  after a reviewed panda safety model change that explicitly validates `ctrl=4` torque
  and its preconditions. That safety change is not part of this work.
- If the EPS firmware enforces the 2.70-2.83 m/s cutout regardless of `ctrl`, comma 4
  alone cannot steer below that speed through `LKAS_COMMAND`. Speed spoofing is prohibited
  and not a workaround; the remaining options are EPS firmware/variant coding that
  enables the factory low-speed mode or an external torque interceptor.
