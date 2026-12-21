# RAM 1500 (DT) alpha longitudinal via DAS_3 — design

Date: 2026-12-21

## Scope and repository layout

- Base: zoompilot `develop` at `2169d9bd2` with `opendbc_repo` submodule pinned to `01d91543074fb18b1c14edd5c648d748f1380061`.
- Local fork: `~/zoompilot`, branch `ram1500-alpha-long`; submodule `~/zoompilot/opendbc_repo`, branch `ram1500-alpha-long-das3`.
- All implementation changes are in the opendbc submodule. The zoompilot branch only advances the `opendbc_repo` submodule pointer once the opendbc work is committed.
- Feature scope is limited to `CAR.RAM_1500_5TH_GEN` (2022 Ram 1500, RAM DT). No Chrysler Pacifica, Jeep, or RAM HD behavior changes.
- The feature is gated by the existing `alpha_long` toggle. With `alpha_long=False`, RAM DT keeps PCM cruise and current stock longitudinal behavior.
- No changes to driver monitoring, stock safety modes, or `CHRYSLER_RAM_DT_STEERING_LIMITS` (`max_torque=350`, `max_rate_up/down=6`, `max_rt_delta=112`, `max_torque_error=80`).
- `DAS_5` (`0x0A3`) and `DAS_4` (`0x0E8`) remain DASM passthroughs; they are never blocked or transmitted by openpilot.

## Verified RAM DT CAN facts

From a 50 Hz `rlog.zst` on the 2022 RAM 1500:

- `DAS_3` (`0x099`, 8 bytes, 50 Hz, Bus 2 -> Bus 0) is the sole longitudinal actuation path.
- Checksum: `chrysler_checksum` / CRC-8 SAE J1850 (`poly=0x1D`, `init=0xFF`, final XOR `0xFF`), verified on 3,000/3,000 frames.
- Counter: 4-bit value at `byte[6] >> 4`.
- `ENGINE_TORQUE_REQUEST`: `4|13@0+ (0.25, -500)` Nm; active observed range `-37.75` to `+290.25` Nm. Stock DASM mirrors live idle torque when ACC is off (`-38.5` to `+2.0` Nm or `0x1FF8` boot sentinel), so openpilot must mirror Bus 2 DAS_3 torque when disengaged to avoid PCM faults.
- `ENGINE_TORQUE_REQUEST_MAX`: `7|1@0+`; `1` for gas/engine-coast, drops to `0` two 20 ms frames before `ACC_DECEL_REQ` rises.
- `DISABLE_FUEL_SHUTOFF`: `23|1@1+`; `1` for positive torque, `0` for decel/idle.
- `ACC_AVAILABLE` (`20|1@0+`), `ACC_ACTIVE` (`21|1@0+`), `ACC_STANDSTILL` (`5|1@0+`), `ACC_GO` (`6|1@1+`).
- `ACC_DECEL_REQ` (`36|3@1+`): `0` no brake, `1` active ACC braking.
- `ACC_DECEL` (`19|12@0+ (0.004885, -16)`) m/s^2: neutral `0x0FFD` (`3.994`), braking begins near `-0.285` m/s^2 (`0x0C91`) and ramps smoothly.
- Bus 1 is empty on the comma RAM harness (`radarUnavailable=True`, vision-only longitudinal).

## Car-side changes (opendbc/car/chrysler)

### values.py

- Add `LONG = 4` to `ChryslerSafetyFlags`.
- In `CarControllerParams.__init__`, for RAM DT set:
  - `LONG_STEP = 2` (50 Hz)
  - `ACCEL_MAX = 2.0`, `ACCEL_MIN = -3.5`
  - `TORQUE_MAX = 320.0`, `TORQUE_MIN = -50.0` Nm
  - `NEUTRAL_DECEL = 3.994` (raw `0x0FFD`)

### interface.py

- In `_get_params`, for `candidate == CAR.RAM_1500_5TH_GEN`:
  - Always set `ret.alphaLongitudinalAvailable = True` and retain `ret.radarUnavailable = True`.
  - When `alpha_long` is true:
    - `ret.openpilotLongitudinalControl = True`
    - `ret.pcmCruise = False`
    - `ret.safetyConfigs[0].safetyParam |= ChryslerSafetyFlags.LONG.value`
    - `ret.longitudinalTuning`: `kpBP=[0., 5., 35.]`, `kpV=[0.8, 0.6, 0.4]`, `kiBP=[0., 35.]`, `kiV=[0.18, 0.12]`
    - `ret.vEgoStopping = 0.5`, `ret.vEgoStarting = 0.5`, `ret.stopAccel = -1.5`, `ret.stoppingDecelRate = 0.8`, `ret.startingState = True`
  - No other candidate gets longitudinal parameters from this branch.

### carstate.py

- On RAM DT, cache the latest Bus 2 DAS_3 fields on `self` for passthrough and idle mirroring:
  - `self.das_3_engine_torque_req`
  - `self.das_3_collision_brk_prep`
  - `self.das_3_acc_decel_req`
  - `self.das_3_acc_decel`
- When `self.CP.openpilotLongitudinalControl` is true:
  - `ret.cruiseState.available = cp_cruise.vl["DAS_3"]["ACC_AVAILABLE"] == 1` (or main ACC state)
  - `ret.accFaulted = cp_cruise.vl["DAS_3"]["ACC_FAULTED"] != 0`
  - `ret.cruiseState.enabled = False` so openpilot's `pcmCruise=False` state machine drives engagement through existing `CarStateExt` cruise-button events (`accelCruise`, `decelCruise`, `resumeCruise`, `cancel`)
  - `ret.cruiseState.standstill = ret.standstill`

### chryslercan.py

- Add `create_das_3(packer, active, available, engine_torque_req, engine_torque_req_max, disable_fuel_shutoff, acc_decel_req, acc_decel, standstill, go, collision_brk_prep=0, acc_brk_prep=0)`.
- Pack `"DAS_3"` on bus 0 (`0x099` via `chrysler_ram_dt_generated`) with all signals above, `ACC_FAULTED=0`, `GR_MAX_REQ=0`.
- Verify DBC `CHECKSUM` and `COUNTER` wiring; `CANPacker` must populate them via `chrysler_checksum`, with explicit counter passed only if the DBC does not handle it.

### carcontroller.py

- When `self.CP.openpilotLongitudinalControl` and `self.frame % self.params.LONG_STEP == 0`, generate one `DAS_3` message from a clean state machine:
  - **Factory AEB passthrough**: if `CS.das_3_collision_brk_prep == 1` or `CS.das_3_acc_decel_req > 1`, forward DASM's `acc_decel_req`, `acc_decel`, `collision_brk_prep` with `engine_torque_req_max=0`, `disable_fuel_shutoff=0`.
  - **Disengaged** (`not CC.longActive`): `active=0`, `available=int(CS.out.cruiseState.available)`, `engine_torque_req=clip(CS.das_3_engine_torque_req, -50.0, 20.0)`, `engine_torque_req_max=0`, `disable_fuel_shutoff=0`, `acc_decel_req=0`, `acc_decel=NEUTRAL_DECEL`, `standstill=0`, `go=0`.
  - **Engaged** (`CC.longActive`): clip `accel = clip(CC.actuators.accel, ACCEL_MIN, ACCEL_MAX)`.
    - **Stopping / standstill hold**: `LongCtrlState.stopping` and `CS.out.standstill`: `standstill=1`, `go=0`, `acc_decel_req=1`, `acc_decel=-1.5`, `engine_torque_req_max=0`, `disable_fuel_shutoff=0`, `engine_torque_req=-30.0`.
    - **Starting / resume**: `LongCtrlState.starting`: `standstill=0`, `go=1`, `acc_decel_req=0`, `acc_decel=NEUTRAL_DECEL`, `engine_torque_req_max=1`, `disable_fuel_shutoff=1`, positive torque ramp.
    - **Active braking** (`accel < -0.25`): enforce the observed two-frame (40 ms) `engine_torque_req_max=0` pre-drop before `acc_decel_req=1` and `acc_decel=accel`; `disable_fuel_shutoff=0`, negative torque `-25.0` to `-36.0` Nm.
    - **Active gas / engine coast** (`accel >= -0.25`): `acc_decel_req=0`, `acc_decel=NEUTRAL_DECEL`, `engine_torque_req_max=1`, `disable_fuel_shutoff=int(accel > 0.0)`, rate-limited torque map clamped to `[TORQUE_MIN, TORQUE_MAX]`, calibrated around `+1.4 m/s^2 ~= 280 Nm`, coast `0 m/s^2 ~= 100 Nm` at highway speed / `25 Nm` at low speed, `-0.25 m/s^2 ~= -15 Nm`.
  - Append `chryslercan.create_das_3(...)` to `can_sends` and set `new_actuators.accel`.
- Skip stock `CRUISE_BUTTONS` cancel/resume and ICBM button TX when `self.CP.openpilotLongitudinalControl` is true.

## Safety changes (opendbc/safety/modes/chrysler.h)

- Add `const uint32_t CHRYSLER_PARAM_LONG = 4U;` and track `bool chrysler_long` in `safety_setup`. Extend the safety globals/declarations cleanly as needed so `test_globals.py` passes.
- Add `CHRYSLER_RAM_DT_LONG_TX_MSGS`:
  - `{CHRYSLER_RAM_DT_LKAS_COMMAND, 0, 8, .check_relay = true}`
  - `{CHRYSLER_RAM_DT_DAS_6, 0, 8, .check_relay = true}`
  - `{CHRYSLER_RAM_DT_DAS_3, 0, 8, .check_relay = true}`
  - Adding `0x99` to TX MSGs auto-blocks Bus 2 -> Bus 0 forwarding while still allowing Bus 0 DASM passthrough of `DAS_5`/`DAS_4`.
- Add `CHRYSLER_RAM_DT_LONG_RX_CHECKS`: existing RAM DT checks plus `CHRYSLER_RAM_DT_CRUISE_BUTTONS` (`0xB1`, bus 0, len 3, 50 Hz, `max_counter=15U`, `ignore_quality_flag=true`).
- `chrysler_rx_hook`:
  - On Bus 2 `DAS_3`, always set `safety.acc_main_on = GET_BIT(msg, 20U)`.
  - Call `pcm_cruise_check(cruise_engaged)` only when `!chrysler_long`.
  - When `chrysler_long` and `msg_matches(msg, CHRYSLER_RAM_DT_CRUISE_BUTTONS, 0U)`: read `cancel=GET_BIT(0)`, `accel=GET_BIT(2)`, `decel=GET_BIT(3)`, `resume=GET_BIT(4)`; on `cancel`, call `exit_controls()`; on rising edge of `(accel || decel || resume)` while `safety.acc_main_on && !safety.brake_pressed`, call `enter_controls()`.
  - Never assign `safety.controls_allowed` directly.
- `chrysler_tx_hook` `DAS_3` (`0x99`) validation:
  - Parse `etr_raw=((msg->data[0] & 0x1FU) << 8) | msg->data[1]`, `etr_max=GET_BIT(7)`, `acc_go=GET_BIT(6)`, `acc_standstill=GET_BIT(5)`, `acc_active=GET_BIT(21)`, `decel_raw=((msg->data[2] & 0x0FU) << 8) | msg->data[3]`, `decel_req=(msg->data[4] >> 4) & 0x07U`.
  - Bounds: `DECEL_MIN_RAW=2559` (`-3.5 m/s^2`), `DECEL_NEUTRAL_RAW=0x0FFD` (`3.994`), `ETR_MIN_RAW=1800` (`-50 Nm`), `ETR_MAX_RAW=3280` (`+320 Nm`), `ETR_IDLE_MAX_RAW=2080` (`+20 Nm`).
  - If `!get_longitudinal_allowed()`: block when `acc_active != 0`, `decel_req != 0`, `decel_raw != DECEL_NEUTRAL_RAW`, `etr_max != 0`, `acc_standstill != 0`, `acc_go != 0`, or torque outside `[ETR_MIN_RAW, ETR_IDLE_MAX_RAW]`.
  - If `get_longitudinal_allowed()`: block when `decel_raw < DECEL_MIN_RAW` or `> DECEL_NEUTRAL_RAW`, torque outside `[ETR_MIN_RAW, ETR_MAX_RAW]`, or `etr_max != 0 && decel_req != 0`.

## Tests and verification

- Add `TestChryslerRamDTLongSafety` to `opendbc/safety/tests/test_chrysler.py` with `SAFETY_PARAM = ChryslerSafetyFlags.RAM_DT | ChryslerSafetyFlags.LONG`, RAM DT DBC/bus, and assertions that `TX_MSGS`, `RELAY_MALFUNCTION_ADDRS`, and `FWD_BLACKLISTED_ADDRS` include `0x99`.
- Cover button engagement/cancel on bus 0, gas/brake disengagement, and `DAS_3` TX checks: inactive blocking, accel/decel bounds, torque bounds, and `etr_max`/`acc_decel_req` mutual exclusion.
- In `opendbc_repo`, run:
  - `scons -u -j$(nproc)`
  - `pytest opendbc/safety/tests/test_chrysler.py opendbc/safety/tests/test_globals.py`
  - `pytest opendbc/car/tests/test_models.py -k RAM_1500_5TH_GEN`
- Fix all compilation, static-check, and test failures before finishing. No push or PR without explicit request.
- comma4 at `192.168.2.77` is for later deploy/road-test; current SSH key auth fails, so deployment commands are documented but not executed here.
