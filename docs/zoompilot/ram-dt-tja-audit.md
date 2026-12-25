# RAM 1500 (DT) lateral A/B, low-speed CAN audit, and TJA/EPS decision tree

## Safety envelope

`chrysler.h` steering limits remain unchanged: `max_torque=350`, `max_rate_up=6`,
`max_rate_down=6`, `max_rt_delta=112`, `max_torque_error=80`. `values.py` keeps
`STEER_MAX=350`. No speed/odometer spoofing, no EPS/panda protection bypass, and no
unverified `LKAS_CONTROL_BIT` values on-road by default. Keep `7c93082` (`0xB1` CRC-8
recomputation) and `d91615d` fixes intact.

## Verified baseline (route `0000007c`, EPS FW `68552788AC`)

- Truck EPS firmware is `68552788AC` (`> 6831`). `opendbc/car/chrysler/interface.py:85`
  only sets `minSteerSpeed = 0.` when `b"68" < fw.fwVersion[:4] <= b"6831"`.
- Openpilot transmitted `LKAS_CONTROL_BIT = 2` (`LKAS`) on `34,323 / 34,323` active
  frames; zero frames of `ctrl=3` (`ABSD`) or `ctrl=4` (`TJA`).
- Across 18 `EPS_3` (`0xA4`) `Activation_Status` transitions, EPS dropped `2 -> 0` at
  `2.69–2.76 m/s` (`6.0–6.2 mph`) and re-engaged `0 -> 2` at `2.82–2.87 m/s`
  (`6.3–6.4 mph`). Below `2.65 m/s`, `284 / 284` frames with `|cmd| > 100`
  (`p50=127`) stayed refused at `act_status=0` with zero `DASM_FAULT`, zero
  `Driver_Override`, and `EPS_2.AUTO_PARK_HAS_CONTROL_2 = 0`.
- Bus-2 `0xA3` observed three payloads: `1c000000` (`35,089`), `1c000001` (`3,575`),
  and `1c000002` (`336`).
- Route `0000007e` repeated the low-speed cutout: `LKAS_CONTROL_BIT=2` on `21,689 / 21,689`
  active frames; 12 `EPS_3` transitions (0 faults, 0 overrides), drops at `2.67–2.77 m/s`
  (`6.0–6.2 mph`) and low-speed re-engagements at `2.81–2.87 m/s` (`6.3–6.4 mph`).
  Bus-2 `0xA3` payloads were `1c000000` (`25,593`), `1c000001` (`3,118`),
  `1c000002` (`121`), plus `18000000` (`384`) and `1c000003` (`7`).
- Analyzer decoding of the `0xA3` exceptions:
  - `18000000` has byte 0 bit 2 = `0` (DBC `FCW_STATE=0`) with byte 3 = `0`; all `384`
    samples had `EPS_3.Activation_Status=0`, `LKAS_CONTROL_BIT=0`, speed `0–0.78 m/s`
    (median `0`), mostly Park (`218`) / Drive (`166`) standstill-low-speed operation.
  - `1c000003` has byte 0 bit 2 = `1` (`FCW_STATE=1`) with byte 3 = `3`; all `7`
    samples were one short burst around `t=502.2–502.4 s` in Drive, no brake, speed
    `1.92–2.45 m/s` (median `2.41`), with openpilot `LKAS_CONTROL_BIT=2` active but
    `EPS_3.Activation_Status=0` (still refused). Neither payload provides low-speed
    steering activation evidence.
- The DBC labels `0xA3` byte 3 as `SET_SPEED_KPH` and byte 0 bit 2 as `FCW_STATE`;
    observed values `0..3` are tracked as companion fields, not assumed to be a true
    vehicle speed setting.

## Low-speed CAN correlation tool

`tools/scripts/car/analyze_ram_dt_lowspeed.py` reads local rlog segments or
openpilot route/segment identifiers and correlates:

- `0xA3` (`DAS_5` on bus 2) raw payloads, byte 0 bit 2 (`0x18` vs `0x1c`), byte 3,
  and byte 6 bit 3 (`0x00` vs `0x08`)
- `0xA4` `EPS_3.Activation_Status`, `DASM_FAULT`, `Driver_Override`, `Hands_on_Wheel`
- `0xA6` `LKAS_COMMAND.STEERING_TORQUE` / `LKAS_CONTROL_BIT`
- `0x31` `EPS_2` (`COLUMN_TORQUE`, `LKAS_STATE`, `AUTO_PARK_HAS_CONTROL_2`)
- `0xFA` `DAS_6`, `0x99` `DAS_3`
- vehicle speed (`carState.vEgo`), gear, and brake

It reports EPS transition speeds and hysteresis, exact low-speed refusal counts,
`0xA3` byte-3 state/transition summaries, and candidate companion bits that change near
EPS transitions, standstill, or Park/Drive changes. Example:

```bash
python3 tools/scripts/car/analyze_ram_dt_lowspeed.py path/to/rlog.zst --format markdown
python3 tools/scripts/car/analyze_ram_dt_lowspeed.py route/segment --format json --output summary.json
```

The script is read-only. Compare saved JSON/Markdown summaries before and after future
TJA probes to see whether any companion bit changed at the 2.7–2.9 m/s boundary.
The analyzer explicitly decodes byte 0 bit 2 (`0x18` vs `0x1c`, DBC `FCW_STATE`),
byte 3 (`0..3`, DBC `SET_SPEED_KPH`), and byte 6 bit 3 (`0x00 <-> 0x08`, which tracks
byte 0 bit 2 in `0000007e`) in `a3.states`, `a3.byte3_transitions`, and
`a3.prefix_counts`; parse `18000000` / `1c000003` through those fields rather than
assuming they are speed or TJA commands.

The `0xA3` byte-3 values in `0000007b` (`0x12..0x14` = `18..20`, `0x2f..0x31` =
`47..49`) versus `0000007e` (`0..3`) are consistent with the DBC `SET_SPEED_KPH`
field (about 12 and 30 mph set-speed values) rather than a low-speed EPS steering
gate: `0000007b` showed no steering acceptance below the 2.7–2.9 m/s EPS cutout, and
the `0000007e` `byte3=3` payloads still had `EPS_3.Activation_Status=0`.

## Read-only UDS/SGW diagnostics

`tools/scripts/car/chrysler_read_only_diag.py` talks to DASM/fwdRadar (`0x753`,
response `0x4d3` with rx offset `-0x280`) and EPS (`0x75a`, response `0x4da`) over
OBD2 on bus 0 with the SGW bypass cable. It requires `pandad` stopped and uses:

- `TesterPresent` (`0x3E`)
- `ReadDTCInformation` (`0x19`, all status masks)
- `ReadDataByIdentifier` (`0x22`, standard SW/HW/calibration and variant-coding
  candidate DIDs)

Default DIDs include `F111`, `F132`, `F170`, `F180`–`F197` standard identifiers,
`D100`, `D111`, and variant candidates `F1A0`–`F1A3`. Add arbitrary IDs with repeated
`--did 0xXXXX` options. `--probe-dids` performs a strictly read-only scan of
`F100`–`F1FF`, `0x2000`, `D100`, and `D111` candidates with a short timeout (default
EPS target; `--probe-ecu` selects DASM/both). VIN (`F190` and any alias with the same
payload) is redacted in saved JSON by default; `--include-vin` is required to retain
it. The script never writes firmware or coding data; only `--clear-dtc` is an explicit
write-like action.

Capture and compare variant bytes:

```bash
# Capture baseline 68552788AC (or an older <=6831 / known TJA EPS)
python3 tools/scripts/car/chrysler_read_only_diag.py --save-json eps_68552788AC.json
python3 tools/scripts/car/chrysler_read_only_diag.py --diff eps_old_6831.json eps_68552788AC.json
```

The capture JSON contains per-ECU DTC records, status availability, tester-present
result, identifier bytes/ASCII, and an explicit `U-code summary` for both ECUs.
Stellantis CAN `0xB1` CRC/counter/lost-message faults are `U`-codes (e.g. `U04xx` /
`U14xx`), not ISO Body `B1xxx` codes; inspect all U-codes alongside the full raw DTC
list after `7c93082` for any remaining bad-CRC or plausibility faults.

Live capture on comma4 (`/data/tmp/ramdt_68552788AC_diag.json`, local copy
`~/Downloads/ramdt_68552788AC_diag.json`; probe copy
`/data/tmp/ramdt_68552788AC_did_probe.json`):
- DASM/fwdRadar `0x753`: 18 DTC records, including 14 `U`-codes; `F132` software
  identifier `04672892AB`; readable IDs `F132`, `F170`, `F18C`, `F190` (redacted),
  `F1A0` (redacted VIN alias).
- EPS `0x75A`: 8 DTC records, including 6 `U`-codes (`U000200`, `U040100`,
  `U042300`, `U045a00`, `U121600`, `U148a00`); `F132` software identifier
  `68552788AC`; readable IDs `D100`, `F111`, `F132`, `F18C`, `F190` (redacted),
  `F1A0` (redacted VIN alias).
- No `B1xxx` DTCs were present. U-code statuses are historical/not-completed rather
  than confirmed: DASM's 14 U-codes are `TEST_FAILED_SINCE_LAST_CLEAR`; EPS has
  `U121600`/`U148a00` `TEST_FAILED_SINCE_LAST_CLEAR` and four U-code tests not
  completed this cycle. A read-only capture cannot prove whether the historical U
  entries predate `7c93082` without clearing.
- `--probe-dids` on EPS scanned 259 candidates and returned 21 positive DIDs:
  `D100`, `F100`, `F10B`, `F10D`, `F110`, `F111`, `F112`, `F113`, `F132`, `F150`,
  `F151`, `F153`, `F154`, `F155`, `F158`, `F15B`, `F160`, `F163`, `F18C`, `F190`,
  `F1A0`. `F110`, `F111`, `F113`, `F190`, and `F1A0` are redacted because they
  contain VIN data; `F1A0`-`F1A3` are not readable coding DIDs (NRC `0x31`).
  Coding/calibration-like readable payloads include `F112=68525396AB`,
  `F160=011e010035160401011201036417061102030703`, `F158=16350704`,
  `F15B=01000000000000000000`, `F150=150700`, `F151=160200`, `F153=160500`, and
  `F154/F155=00d2`. Path B should diff these readable F1xx bytes against a `<= 6831`
  or known TJA-enabled Stellantis EPS before accepting Path C; if no low-speed enable
  appears, proceed to a strictly controlled parked/bench Path A test.
- The full local JSON is VIN-redacted by default; keep VIN/raw dumps out of git.

## TJA / steer-to-zero decision tree

### Path A — TJA/ABSD protocol test

Test whether `68552788AC` accepts `LKAS_CONTROL_BIT=4` (`TJA`) or `3` (`ABSD`) only in
a parked/bench or strictly controlled, safety-reviewed harness. Never enable an
unverified control bit on-road by default.

Current `chrysler.h` derives `steer_req` only from `(data[3] & 0x7U) == 2U`; control
bits `3`/`4` with nonzero torque are rejected by `steer_torque_cmd_checks`. Supporting
them requires an explicit, reviewed safety-model change and new safety tests; that is
not part of this toolkit. Before any such change:

1. Capture full-rate `0xA6`, `0xA4`, `0xA3`, `0xFA`, `0x99`, `0x31`, and `0xA4` on a
   factory TJA/ABSD Stellantis vehicle or a safe bench setup.
2. Use `analyze_ram_dt_lowspeed.py` to identify required `0xA3` / `DAS_6` companion
   bits, CRC/counter behavior, and preconditions (speed, gear, brake, hands-on-wheel,
   selected mode).
3. Prove `EPS_3.Activation_Status == 2` is logged below `2.5 m/s` with the candidate
   bit and companion frame set before changing any default or safety gate.
4. Keep all torque/rate caps and checksum/counter validation unchanged.

#### Parked zero-torque Path A probe

`tools/scripts/car/ram_dt_lkas_control_probe.py` is the first controlled Path A
observation tool. It uses the unmodified production Chrysler panda safety mode and
sends only `LKAS_COMMAND` frames with `STEERING_TORQUE=0`; it aborts unless bus-0
`ESP_8.Vehicle_Speed == 0` and `Transmission_Status.Gear_State == P`, and never
writes UDS or coding data. Run it only with the truck parked in `P`, ignition `RUN`,
and `pandad` stopped:

```bash
python3 tools/scripts/car/ram_dt_lkas_control_probe.py --confirm-parked \
  --bits 2,3,4 --hold-s 0.8 --save-json /data/tmp/ramdt_lkas_ctrl_probe.json
```

This zero-torque probe can show whether `LKAS_CONTROL_BIT=3/4` changes `EPS_3` or
creates faults at standstill, but it cannot prove low-speed torque acceptance (the
production safety mode rejects nonzero torque when `steer_req` is not bit `2`). Any
nonzero-torque Park/bench test needs a separately reviewed test harness and safety
case.

### Path B — Variant coding / calibration

Use `--save-json` on `68552788AC` and `--diff` against an older `<= 6831` Ram DT EPS or
a known TJA-enabled Stellantis EPS dump. Focus on `F187`/`F188`/`F189`/`F191`/`F194`
identity bytes and the `F1A0`–`F1A3` variant candidates (or add the exact coding DIDs
from the service documentation with `--did`).

If the diff shows a TJA/low-speed steering enable flag inside `68552788AC`, document
the exact read/verify workflow and perform any write manually with the appropriate
service tool after a backup; keep write operations out of automated scripts. Verify
success only by logging `EPS_3.Activation_Status == 2` below `2.5 m/s` in a controlled
test, then review whether `interface.py` should be updated with that verified
firmware/capability evidence.

### Path C — Hardware / firmware limit

If `68552788AC` refuses all bus-0 modes below `~2.75 m/s` (`6.2 mph`) regardless of
`LKAS_CONTROL_BIT`:

- Option C1: an older EPS firmware `<= 6831` (the condition at `interface.py:85` is
  `b"68" < fw.fwVersion[:4] <= b"6831"`) may restore steer-to-zero, but only if verified
  with the same evidence.
- Option C2: explicitly document and accept `6.2 mph` as the hard EPS limit for
  `68552788AC`.

Do not hardcode `minSteerSpeed = 0.` for `68552788AC` until `EPS_3.Activation_Status == 2`
is actually logged below `2.5 m/s`. Do not use speed spoofing or bypass EPS/panda
protections as a workaround.

## Lateral A/B controls (inside existing safety caps)

Route `0000007c` data: overall saturation dropped to `10.7%` (from `20.3%` in `7a`
and `16.5%` in `7b`); `med(eps/cmd)` was `0.53` (`0–15 mph`), `0.76` (`15–25`),
`0.87` (`25–35`), `0.89` (`35–45`), `0.96` (`45–67`); `p95 |curvErr|` was `0.06760`
(`0–15 mph`), `0.00618` (`15–25`), `0.00311` (`25–35`), `0.00105` (`35–45`), `0.00075`
(`45–67`); phase lag across 11 active segments had median EPS torque lag `60 ms`
(`40–100 ms`) and median curvature lag `400 ms`.

Route `0000007e` with `steerActuatorDelay = 0.16 s` reduced saturation to `1.00%`
(`0` `steerSaturated` alerts) and `p95 |curvErr|` to `0.00161 1/m` (`25–35 mph`).
That `0.16 s` run is retained as historical evidence; the later route `0000008a`
work moved the reversible `RamDtSteerActuatorDelay` sweep to `0.22–0.30 s` with a
`0.24 s` default/start. Toggle `NeuralNetworkLateralControl` on the same road with the
same delay inside the unchanged `350` torque cap.

Route `0000008a` confirmed highway curvature lag around `500 ms` versus the prior
`0.160 s` `steerActuatorDelay`, causing over-correction on a clean sweeping bend
(`seg04`, peak jerk `7.44 m/s³`). Start the delay sweep at `0.24 s`.

Reversible parameters for a clean A/B drive:

- `RamDtSteerActuatorDelay`: default/start `0.24 s`; sweep range `0.22–0.30 s`
  (compare `0.22`, `0.24`, `0.26`, `0.30` s on `20–45 mph` curves and `60–65 mph`
  sweeping highway). A persisted `/data/params/d/RamDtSteerActuatorDelay` value
  overrides this default; clear or set it on the comma before judging the new default.
- `RamDtMaxLatAccel`: default `2.0`; sweep candidates `1.8`, `2.0`, `2.2`.
- `TorqueParamsOverrideEnabled=1` plus `TorqueParamsOverrideLatAccelFactor` and
  `TorqueParamsOverrideFriction` (requires `EnforceTorqueControl=1` to take effect):
  fitted route `0000008a` torqued LAF was `~1.84–1.87`; the route 8b/8c low-speed
  tracking dip led to dialing the default friction back to `0.06`. Test candidates
  LAF `1.80 / 1.85 / 1.90`, friction `0.05 / 0.06 / 0.08`; `[2.0, 2.0, 0.05]` is
  the clean fallback for A/B.
- `NeuralNetworkLateralControl`: `0` off, `1` on for the NNLC A/B drive; keep
  `LateralJerkTorqueController=0` so the comparison isolates the model controller.

Example A/B sequence isolating NNLC (`RAM_1500_5TH_GEN.json`) versus the base torque
controller:

```bash
param set RamDtSteerActuatorDelay 0.24
param set RamDtMaxLatAccel 2.0
param set TorqueParamsOverrideEnabled 0
param set LateralJerkTorqueController 0
param set NeuralNetworkLateralControl 1
# restart openpilot; drive 20-45 mph curves and straight/sweeping highway; save route
param set NeuralNetworkLateralControl 0
# restart openpilot; repeat the same road/lighting/traffic conditions
param set TorqueParamsOverrideEnabled 1
param set TorqueParamsOverrideLatAccelFactor 1.85
param set TorqueParamsOverrideFriction 0.060
# restart openpilot for the fitted-override sweep; keep STEER_MAX=350 unchanged
```

The `override.toml` RAM DT entry is now `[1.85, 2.0, 0.06]` (dialed-back friction
after 8b/8c low-speed tracking dipped), with `[2.0, 2.0, 0.05]` kept as the clean
fallback. The grid above is reversible and remains inside the unchanged safety
envelope.

### Steering override release ramp

`seg11` logged a controller command jump of up to `172` raw torque units per 20 ms
when `steeringPressed` cleared, and `seg09` logged `80`. The controller paths using
`LatControlTorqueExt` did not ramp the commanded torque after release (v2 had an
error-only ramp; the NNLC/jerk-aware override path returned its PID output directly).
The original `0.5 s / 0.5x` ramp over-damped 85% of post-release frames on routes
8b/8c. It is now `0.22 s` at `0.75x` the car's slew schedule (RAM DT: about
`4.5 Nm` per 20 ms, still inside the unchanged `chrysler.h` `max_rate_up/down=6`
and `max_torque=350`), followed by a full-safety-slew settle until the command
catches up. It shapes only the controller command; carcontroller safety limits remain
authoritative.

## Longitudinal follow-up (route `0000008a`)

- The `280.0 Nm` `DAS_3` plateau was not a safety/DBC scaling cap: `chrysler.h`
  permits `ETR` raw `1800..3280` (`-50..320 Nm`) and `values.py` sets
  `TORQUE_MAX=320`. The cap was the hardcoded top endpoint `280.0` in
  `carcontroller.py`'s `np.interp(applied_accel, [-0.25, 0.0, 1.4], [-15, coast, 280])`.
  It now uses `self.params.TORQUE_MAX` (`320 Nm`).
- Positive-accel slew is `6.0 Nm/cycle` only above `10 m/s` with
  `applied_accel > 0.15 m/s²`; near-zero accel, braking transitions, starting, and
  standstill hold stay at `4.0 Nm/cycle`.
- The flat-road `COAST_TORQUE_V` table remains `113 Nm` at `23–30 m/s`. Route
  `0000008a` uphill `20–26`/`26–30 m/s` medians (`214.8`/`196.2 Nm`) are grade-driven;
  do not bake `200+ Nm` into the flat table. Grade torque should remain in the
  longitudinal accel request/feedforward path; the higher `320 Nm` ceiling and
  positive-accel rate scaling provide headroom without changing the flat coast table.

## Stock-ACC climb logging checklist

Current logging is sufficient to capture stock DASM bus-2 `DAS_3` (`0x99`) when
openpilot longitudinal is off: `carstate.py` uses the bus-2 camera parser for
`RAM_CARS`, raw CAN events include bus 2, and the DBC defines both
`ENGINE_TORQUE_REQUEST` (0.25 Nm/LSB, offset -500) and `GR_MAX_REQ` (bits 32..35,
0..15). `GR_MAX_REQ` is not exposed in `CarState`, so decode it from the bus-2
`0x99` raw frames.

1. Park/verify stock ACC mode: disable openpilot longitudinal (`alphaLongitudinal`
   off or openpilot off), start stock ACC, confirm bus-2 `DAS_3` has `ACC_ACTIVE=1`
   and both `ENGINE_TORQUE_REQUEST` and `GR_MAX_REQ` decode cleanly.
2. Drive one sustained highway climb at steady stock ACC set speed with no lead,
   brake, or driver torque; hold the same lane/gear until the truck downshifts or
   reaches steady climb speed. Note the start/end timestamps.
3. Pull the rlog and decode all bus-2 `0x99` `DAS_3` frames: record maximum
   `ENGINE_TORQUE_REQUEST` (not clipped to 320 by our controller), any nonzero
   `GR_MAX_REQ` and gear/speed at that moment, and verify counter/checksum health.
   Keep `chrysler.h` unchanged until this factory data is reviewed.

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
    nonzero and are rejected by `steer_torque_cmd_checks`.
- `EPS_3` (`0xA4`, 8 bytes): `DASM_FAULT` 34|1@0+, `Driver_Override` 35|1@0+,
  `Activation_Status` 48|3@1+, `Hands_on_Wheel` 51|1@0+, counter/checksum.
- `DAS_3` (`0x99`): `ACC_AVAILABLE` bit 20, `ACC_ACTIVE` bit 21, `ACC_STANDSTILL` bit 5,
  `ACC_GO` bit 6, `ACC_DECEL_REQ` bits 36..38, `ACC_DECEL` bits 19..30; `DAS_4` (`0xE8`)
  has `ACC_STATE` bits 38..40 and `ACC_FAULTED` bit 50; `DAS_5` (`0x271` after RAM
  remap, wire address `0xA3`) has `WHEEL_TORQUE_REQUEST` and
  `WHEEL_TORQUE_REQUEST_ACTIVE`; `DAS_6` (`0xFA`) has the LKAS HUD/disabled fields.
- No TJA-specific handshake/status signal is currently modeled in
  `chrysler_ram_dt.dbc`; capture raw frames and compare against a factory TJA vehicle
  before claiming a protocol requirement.
