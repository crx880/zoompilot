#!/usr/bin/env python3
"""Correlate RAM DT low-speed CAN frames and EPS_3 activation transitions.

Reads one or more rlog.zst segments (local paths, routes, or route/segment
identifiers supported by openpilot's LogReader) and summarizes:
  - EPS_3 (0xA4) Activation_Status transition speeds and hysteresis
  - LKAS_COMMAND (0xA6) LKAS_CONTROL_BIT values and low-speed refusals
  - DAS_5 / 0xA3 byte-3 states (observed 00/01/02) and transitions
  - candidate companion bits that change near EPS transitions, standstill,
    or Park/Drive changes

Output is a compact JSON/Markdown summary intended for comparing drives.
No CAN messages are transmitted; this tool is read-only.
"""
import argparse
import bisect
import json
import statistics
from collections import Counter, defaultdict
from pathlib import Path

from opendbc.can.dbc import DBC

DBC_NAME = "chrysler_ram_dt_generated"
TARGET_ADDRESSES = {
  0x31: "EPS_2",
  0x99: "DAS_3",
  0xA3: "DAS_5",
  0xA4: "EPS_3",
  0xA6: "LKAS_COMMAND",
  0xFA: "DAS_6",
}
IGNORED_SIGNALS = ("COUNTER", "CHECKSUM")
DEFAULT_MAX_SPEED_MPS = 15.0 * 0.44704


def decode_frame(dbc, address: int, dat: bytes) -> dict[str, float]:
  """Decode DBC signals for one frame without counter/checksum rejection."""
  msg = dbc.addr_to_msg.get(address)
  if msg is None:
    return {}
  out = {}
  for name, sig in msg.sigs.items():
    raw = sig.get_raw_value(dat)
    if sig.is_signed:
      raw -= ((raw >> (sig.size - 1)) & 0x1) * (1 << sig.size)
    out[name] = raw * sig.factor + sig.offset
  return out


def _nearest(items: list, t_ns: int):
  if not items:
    return None
  idx = bisect.bisect_left(items, t_ns, key=lambda x: x[0])
  if idx == 0:
    return items[0]
  if idx >= len(items):
    return items[-1]
  before, after = items[idx - 1], items[idx]
  return before if t_ns - before[0] <= after[0] - t_ns else after


def _ignored_bits(dbc, address: int) -> set[tuple[int, int]]:
  msg = dbc.addr_to_msg.get(address)
  if msg is None:
    return set()
  bits: set[tuple[int, int]] = set()
  for name in IGNORED_SIGNALS:
    sig = msg.sigs.get(name)
    if sig is None:
      continue
    for bit in range(64):
      test = bytearray(8)
      test[bit // 8] |= 1 << (bit % 8)
      if sig.get_raw_value(test) != 0:
        bits.add((bit // 8, bit % 8))
  return bits


def _speed_stats(values: list[float]) -> dict[str, float | None]:
  if not values:
    return {"min_mps": None, "median_mps": None, "max_mps": None}
  return {
    "min_mps": round(min(values), 3),
    "median_mps": round(statistics.median(values), 3),
    "max_mps": round(max(values), 3),
  }


def _range_summary(values: list[float]) -> dict[str, float | int | None]:
  if not values:
    return {"count": 0, "min_mps": None, "max_mps": None}
  return {"count": len(values), "min_mps": round(min(values), 3), "max_mps": round(max(values), 3)}


def _gear(value) -> str:
  text = str(value).lower()
  if "." in text:
    text = text.rsplit(".", 1)[-1]
  return text


def _transition_list(states: list, gap_s: float = 0.25):
  transitions = []
  prev = None
  for state in states:
    gear = _gear(state[2])
    if prev is not None and gear != prev:
      transitions.append((state[0], prev, gear))
    prev = gear
  return transitions


def analyze_frames(can_frames: list[tuple[int, int, int, bytes]], car_states: list[tuple],
                   dbc=None, max_speed_mps: float = DEFAULT_MAX_SPEED_MPS) -> dict:
  """Analyze decoded frames and carState samples.

  can_frames: (t_ns, bus, address, payload)
  car_states: (t_ns, v_ego_mps, gear, brake_pressed, gas_pressed)
  """
  dbc = dbc or DBC(DBC_NAME)
  states = sorted(car_states, key=lambda x: x[0])
  frames = sorted(can_frames, key=lambda x: x[0])

  def state_at(t_ns: int):
    return _nearest(states, t_ns) or (t_ns, 0.0, "unknown", False, False)

  frame_counts: dict[str, Counter[str]] = defaultdict(Counter)
  decoded_by_bus_addr: dict[tuple[int, int], list[tuple[int, dict[str, float], bytes]]] = defaultdict(list)
  for t_ns, bus, address, dat in frames:
    if address not in TARGET_ADDRESSES:
      continue
    frame_counts[f"0x{address:02x}"][f"bus{bus}"] += 1
    decoded = decode_frame(dbc, address, dat) if len(dat) >= 8 else {}
    decoded_by_bus_addr[(bus, address)].append((t_ns, decoded, bytes(dat)))

  # EPS_3 transitions and activation state counts.
  eps3_seen = set()
  eps3_frames = []
  for (bus, address), items in decoded_by_bus_addr.items():
    if address != 0xA4:
      continue
    for t, d, dat in items:
      key = (t, dat)
      if key in eps3_seen:
        continue
      eps3_seen.add(key)
      eps3_frames.append((t, d, bus, dat))
  eps3_frames.sort(key=lambda x: x[0])
  eps3_ref = [(t, d) for t, d, _, _ in eps3_frames]
  eps3_transitions = []
  activation_counts: Counter[str] = Counter()
  prev_act = None
  for t_ns, d, bus, _dat in eps3_frames:
    act = int(round(d.get("Activation_Status", 0.0)))
    activation_counts[str(act)] += 1
    if prev_act is not None and act != prev_act:  # reaction to previous EPS_3 frame
      _, speed, gear, brake, _ = state_at(t_ns)
      eps3_transitions.append({
        "t_s": round((t_ns - frames[0][0]) / 1e9, 3) if frames else 0.0,
        "bus": bus,
        "prev": prev_act,
        "next": act,
        "speed_mps": round(speed, 3),
        "speed_mph": round(speed / 0.44704, 2),
        "das_fault": int(round(d.get("DASM_FAULT", 0.0))),
        "driver_override": int(round(d.get("Driver_Override", 0.0))),
        "hands_on_wheel": int(round(d.get("Hands_on_Wheel", 0.0))),
      })
    prev_act = act

  drop_speeds = [x["speed_mps"] for x in eps3_transitions
                 if x["prev"] == 2 and x["next"] == 0 and x["speed_mps"] <= max_speed_mps]
  reengage_speeds = [x["speed_mps"] for x in eps3_transitions
                     if x["prev"] == 0 and x["next"] == 2 and x["speed_mps"] <= max_speed_mps]
  hysteresis = None
  if drop_speeds and reengage_speeds:
    hysteresis = round(min(reengage_speeds) - max(drop_speeds), 3)

  # LKAS_COMMAND control-bit values and low-speed refusal statistics.
  lkas_frames = []
  for (bus, address), items in decoded_by_bus_addr.items():
    if address == 0xA6:
      lkas_frames.extend((t, d, bus) for t, d, _ in items)
  lkas_frames.sort(key=lambda x: x[0])
  lk_control_bits: dict[str, Counter[str]] = defaultdict(Counter)
  lk_active_frames: Counter[str] = Counter()
  for _t_ns, d, bus in lkas_frames:
    bit = str(int(round(d.get("LKAS_CONTROL_BIT", 0.0))))
    lk_control_bits[str(bus)][bit] += 1
    if int(round(d.get("LKAS_CONTROL_BIT", 0.0))) != 0:
      lk_active_frames[str(bus)] += 1

  eps2_seen = set()
  eps2_frames = []
  for (_bus, address), items in decoded_by_bus_addr.items():
    if address != 0x31:
      continue
    for t, d, dat in items:
      key = (t, dat)
      if key in eps2_seen:
        continue
      eps2_seen.add(key)
      eps2_frames.append((t, d))
  eps2_frames.sort(key=lambda x: x[0])
  refusal_threshold = 2.65
  refusal_torque = 100.0
  refusal_frames = 0
  refused_frames = 0
  refusal_cmds = []
  refusal_act = Counter()
  refusal_fault = 0
  refusal_override = 0
  refusal_auto_park = 0
  refusal_sources: Counter[str] = Counter()
  for t_ns, d, bus in lkas_frames:
    torque = abs(d.get("STEERING_TORQUE", 0.0))
    cmd = torque
    _, speed, _, _, _ = state_at(t_ns)
    if speed >= refusal_threshold or cmd <= refusal_torque:
      continue
    refusal_frames += 1
    refusal_cmds.append(cmd)
    eps = _nearest(eps3_ref, t_ns) if eps3_ref else None
    eps_d = eps[1] if eps is not None else {}
    refusal_sources[str(bus)] += 1
    act = int(round(eps_d.get("Activation_Status", -1.0)))
    refusal_act[str(act)] += 1
    if act == 0:
      refused_frames += 1
    if int(round(eps_d.get("DASM_FAULT", 0.0))) == 1:
      refusal_fault += 1
    if int(round(eps_d.get("Driver_Override", 0.0))) == 1:
      refusal_override += 1
    eps2 = _nearest(eps2_frames, t_ns) if eps2_frames else None
    if eps2 is not None and int(round(eps2[1].get("AUTO_PARK_HAS_CONTROL_2", 0.0))) == 1:
      refusal_auto_park += 1

  # 0xA3 / DAS_5 payload state: byte 0 bit 2 (0x18 vs 0x1c) and byte 3 (0..3).
  primary_lk_bus = None
  if lk_active_frames:
    primary_lk_bus = max(lk_active_frames, key=lk_active_frames.__getitem__)
  elif lk_control_bits:
    primary_lk_bus = max(lk_control_bits, key=lambda b: sum(lk_control_bits[b].values()))
  lk_ref = sorted(((t, d) for t, d, b in lkas_frames if primary_lk_bus is not None and str(b) == primary_lk_bus), key=lambda x: x[0])
  a3_all = []
  for (bus, address), items in decoded_by_bus_addr.items():
    if address == 0xA3:
      a3_all.extend((t, bus, dat, d) for t, d, dat in items)
  a3_bus2 = [x for x in a3_all if x[1] == 2]
  a3_frames = sorted(a3_bus2 if a3_bus2 else a3_all, key=lambda x: x[0])
  payload_counts: Counter[str] = Counter()
  prefix_counts: Counter[str] = Counter()
  bit2_counts: Counter[str] = Counter()
  byte3_counts: Counter[str] = Counter()
  byte6_counts: Counter[str] = Counter()
  byte6_bit3_counts: Counter[str] = Counter()
  a3_state_samples: dict[tuple[int, int], list[tuple[float, str, bool, int]]] = defaultdict(list)
  a3_explicit_samples: dict[tuple[int, int, int, int], list[tuple[float, str, bool, int]]] = defaultdict(list)
  a3_explicit_lk_bits: dict[tuple[int, int, int, int], Counter[str]] = defaultdict(Counter)
  a3_explicit_times: dict[tuple[int, int, int, int], list[float]] = defaultdict(list)
  a3_explicit_torques: dict[tuple[int, int, int, int], list[float]] = defaultdict(list)
  a3_transitions = []
  prev_a3 = None
  for t_ns, bus, dat, _d in a3_frames:
    payload_counts[dat.hex()] += 1
    prefix = dat[:4].hex() if len(dat) >= 4 else dat.hex()
    prefix_counts[prefix] += 1
    byte0 = dat[0] if len(dat) > 0 else 0xFF
    bit2 = (byte0 >> 2) & 1
    b3 = dat[3] if len(dat) > 3 else 0xFF
    byte6 = dat[6] if len(dat) > 6 else 0xFF
    bit3 = (byte6 >> 3) & 1
    bit2_counts[str(bit2)] += 1
    byte3_counts[str(b3)] += 1
    byte6_counts[str(byte6)] += 1
    byte6_bit3_counts[str(bit3)] += 1
    _, speed, gear, brake, _ = state_at(t_ns)
    act = int(round(_nearest(eps3_ref, t_ns)[1].get("Activation_Status", 0.0))) if eps3_ref else -1
    sample = (speed, gear, brake, act)
    a3_state_samples[(bit2, b3)].append(sample)
    key = (byte0, bit2, b3, byte6)
    a3_explicit_samples[key].append(sample)
    a3_explicit_times[key].append(round((t_ns - frames[0][0]) / 1e9, 3) if frames else 0.0)
    if lk_ref:
      lk = _nearest(lk_ref, t_ns)
      if lk is not None:
        lk_d = lk[1]
        a3_explicit_lk_bits[key][str(int(round(lk_d.get("LKAS_CONTROL_BIT", 0.0))))] += 1
        a3_explicit_torques[key].append(abs(lk_d.get("STEERING_TORQUE", 0.0)))
    rec = (t_ns, bus, byte0, bit2, b3, byte6, bit3)
    if prev_a3 is not None and (byte0, b3, byte6) != (prev_a3[2], prev_a3[4], prev_a3[5]):
      a3_transitions.append({
        "t_s": round((t_ns - frames[0][0]) / 1e9, 3) if frames else 0.0,
        "bus": bus,
        "prev": prev_a3[4],
        "next": b3,
        "prev_byte0": prev_a3[2],
        "next_byte0": byte0,
        "prev_bit2": prev_a3[3],
        "next_bit2": bit2,
        "prev_byte3": prev_a3[4],
        "next_byte3": b3,
        "prev_byte6": prev_a3[5],
        "next_byte6": byte6,
        "prev_bit3": prev_a3[6],
        "next_bit3": bit3,
        "speed_mps": round(speed, 3),
        "gear": gear,
        "brake": bool(brake),
      })
    prev_a3 = rec

  byte3_states = []
  for (bit2, b3), samples in sorted(a3_state_samples.items(), key=lambda kv: (kv[0][1], kv[0][0])):
    speeds = [s[0] for s in samples]
    gears = Counter(s[1] for s in samples)
    acts = Counter(str(s[3]) for s in samples)
    byte3_states.append({
      "byte3": int(b3),
      "byte0_bit2": bit2,
      "count": len(samples),
      "speed": _speed_stats(speeds),
      "gears": dict(gears),
      "brake_fraction": round(sum(1 for s in samples if s[2]) / len(samples), 3),
      "eps3_activation_counts": dict(acts),
    })

  a3_states = []
  for (byte0, bit2, b3, byte6), samples in sorted(a3_explicit_samples.items()):
    speeds = [s[0] for s in samples]
    key = (byte0, bit2, b3, byte6)
    times = a3_explicit_times[key]
    torques = a3_explicit_torques.get(key, [])
    a3_states.append({
      "byte0": int(byte0),
      "byte0_bit2": bit2,
      "byte3": int(b3),
      "byte6": int(byte6),
      "byte6_bit3": (byte6 >> 3) & 1,
      "prefix": f"{byte0:02x}0000{b3:02x}",
      "dbc": {"FCW_STATE": bit2, "SET_SPEED_KPH": int(b3)},
      "count": len(samples),
      "first_t_s": times[0] if times else None,
      "last_t_s": times[-1] if times else None,
      "speed": _speed_stats(speeds),
      "gears": dict(Counter(s[1] for s in samples)),
      "brake_fraction": round(sum(1 for s in samples if s[2]) / len(samples), 3),
      "eps3_activation_counts": dict(Counter(str(s[3]) for s in samples)),
      "lk_control_bits": dict(a3_explicit_lk_bits.get(key, {})),
      "abs_lk_torque_p50": round(statistics.median(torques), 3) if torques else None,
    })

  # Candidate companion bits: scan target messages, skipping counter/checksum bits.
  candidate_bits = _candidate_bits(dbc, frames, states, eps3_transitions, max_speed_mps)

  speeds = [s[1] for s in states]
  gears_all = Counter(_gear(s[2]) for s in states)
  duration_s = round((frames[-1][0] - frames[0][0]) / 1e9, 3) if len(frames) >= 2 else 0.0

  return {
    "duration_s": duration_s,
    "speed": _speed_stats(speeds),
    "gears": dict(gears_all),
    "frames": {addr: dict(counts) for addr, counts in sorted(frame_counts.items())},
    "eps3": {
      "activation_counts": dict(activation_counts),
      "transitions": eps3_transitions,
      "drop_speeds_mps": drop_speeds,
      "reengage_speeds_mps": reengage_speeds,
      "hysteresis_mps": hysteresis,
      "drops": _range_summary(drop_speeds),
      "reengages": _range_summary(reengage_speeds),
    },
    "lk_control_bits": {bus: dict(counts) for bus, counts in sorted(lk_control_bits.items())},
    "lk_active_frames": dict(lk_active_frames),
    "low_speed_refusal": {
      "speed_threshold_mps": refusal_threshold,
      "torque_threshold": refusal_torque,
      "frames": refusal_frames,
      "refused": refused_frames,
      "p50_abs_cmd": round(statistics.median(refusal_cmds), 3) if refusal_cmds else None,
      "act_status_counts": dict(refusal_act),
      "das_fault_count": refusal_fault,
      "driver_override_count": refusal_override,
      "auto_park_control_count": refusal_auto_park,
      "sources": dict(refusal_sources),
    },
    "a3": {
      "source_bus": 2,
      "payloads": dict(sorted(payload_counts.items())),
      "prefix_counts": dict(sorted(prefix_counts.items())),
      "bit2_counts": dict(sorted(bit2_counts.items(), key=lambda kv: int(kv[0]))),
      "byte3_counts": dict(sorted(byte3_counts.items(), key=lambda kv: int(kv[0]))),
      "byte6_counts": dict(sorted(byte6_counts.items(), key=lambda kv: int(kv[0]))),
      "byte6_bit3_counts": dict(sorted(byte6_bit3_counts.items(), key=lambda kv: int(kv[0]))),
      "byte3_states": byte3_states,
      "states": a3_states,
      "byte3_transitions": a3_transitions,
      "dbc_byte3_field_note": "DAS_5 byte0 bit2, byte3, and byte6 bit3 (0x00/0x08) are tracked as companion fields; DBC byte3 is SET_SPEED_KPH.",
    },
    "candidate_bits": candidate_bits,
  }


def _candidate_bits(dbc, frames: list[tuple[int, int, int, bytes]], states: list[tuple],
                    eps_transitions: list[dict], max_speed_mps: float) -> list[dict]:
  if not frames:
    return []
  state_times = [s[0] for s in states]
  start_ns = frames[0][0]
  eps_times = [start_ns + int(x["t_s"] * 1e9) for x in eps_transitions]
  gear_trans = _transition_list(states)
  gear_times = [x[0] for x in gear_trans]
  ignored = {addr: _ignored_bits(dbc, addr) for addr in TARGET_ADDRESSES}
  last_payload: dict[tuple[int, int], bytes] = {}
  changes: dict[tuple[int, int, int, int], list[dict]] = defaultdict(list)
  change_counts: Counter[tuple[int, int, int, int]] = Counter()

  for t_ns, bus, address, dat in frames:
    if address not in TARGET_ADDRESSES or len(dat) != 8:
      continue
    key = (bus, address)
    prev = last_payload.get(key)
    last_payload[key] = bytes(dat)
    if prev is None:
      continue
    idx = bisect.bisect_left(state_times, t_ns)
    if idx < len(states) and (idx == 0 or t_ns - states[idx - 1][0] >= states[idx][0] - t_ns):
      state = states[idx]
    elif idx > 0:
      state = states[idx - 1]
    else:
      state = (t_ns, 0.0, "unknown", False, False)
    _, speed, gear, brake, _ = state
    gear = _gear(gear)
    for byte_i in range(8):
      diff = prev[byte_i] ^ dat[byte_i]
      if not diff:
        continue
      for bit_i in range(8):
        if not (diff & (1 << bit_i)) or (byte_i, bit_i) in ignored[address]:
          continue
        bk = (bus, address, byte_i, bit_i)
        change_counts[bk] += 1
        if len(changes[bk]) < 25:
          changes[bk].append({
            "t_s": round((t_ns - start_ns) / 1e9, 3),
            "speed_mps": round(speed, 3),
            "gear": gear,
            "brake": bool(brake),
            "old": (prev[byte_i] >> bit_i) & 1,
            "new": (dat[byte_i] >> bit_i) & 1,
          })

  result = []
  for bk, samples in changes.items():
    bus, address, byte_i, bit_i = bk
    eps_hits = 0
    low_speed_hits = 0
    standstill_hits = 0
    gear_hits = 0
    for sample in samples:
      t_ns = start_ns + int(sample["t_s"] * 1e9)
      if any(abs(t_ns - et) <= 250_000_000 for et in eps_times):
        eps_hits += 1
      if sample["speed_mps"] <= max_speed_mps and 2.4 <= sample["speed_mps"] <= 3.1:
        low_speed_hits += 1
      if sample["speed_mps"] <= 0.2:
        standstill_hits += 1
      if any(abs(t_ns - gt) <= 250_000_000 for gt in gear_times):
        gear_hits += 1
    if eps_hits or low_speed_hits or standstill_hits or gear_hits:
      result.append({
        "bus": bus,
        "address": f"0x{address:02x}",
        "message": TARGET_ADDRESSES[address],
        "byte": byte_i,
        "bit": bit_i,
        "changes": change_counts[bk],
        "eps3_transition_hits": eps_hits,
        "low_speed_changes": low_speed_hits,
        "standstill_changes": standstill_hits,
        "gear_change_hits": gear_hits,
        "samples": samples[:5],
      })
  result.sort(key=lambda x: (
    -x["eps3_transition_hits"], -x["low_speed_changes"], -x["standstill_changes"],
    -x["gear_change_hits"], x["address"], x["byte"], x["bit"],
  ))
  return result[:40]


def read_log(inputs: list[str]) -> tuple[list[tuple[int, int, int, bytes]], list[tuple]]:
  from openpilot.tools.lib.logreader import LogReader

  frames: list[tuple[int, int, int, bytes]] = []
  states: list[tuple] = []
  for msg in LogReader(inputs):
    t_ns = int(msg.logMonoTime)
    if msg.which() == "can":
      for c in msg.can:
        if c.address in TARGET_ADDRESSES:
          frames.append((t_ns, int(c.src), int(c.address), bytes(c.dat)))
    elif msg.which() == "carState":
      cs = msg.carState
      states.append((t_ns, float(cs.vEgo), str(cs.gearShifter), bool(cs.brakePressed), bool(cs.gasPressed)))
  frames.sort(key=lambda x: x[0])
  states.sort(key=lambda x: x[0])
  return frames, states


def render_markdown(result: dict, inputs: list[str] | None = None) -> str:
  lines = ["# RAM DT low-speed CAN/EPS analysis"]
  if inputs:
    lines.append(f"- inputs: {', '.join(inputs)}")
  lines.append(f"- duration_s: {result['duration_s']}")
  sp = result["speed"]
  lines.append(f"- speed_mps: min {sp['min_mps']} / median {sp['median_mps']} / max {sp['max_mps']}")
  lines.append(f"- gears: {result['gears']}")
  lines.append("")
  lines.append("## EPS_3 (0xA4) Activation_Status")
  ep = result["eps3"]
  lines.append(f"- activation_counts: {ep['activation_counts']}")
  lines.append(f"- drops (2->0): {ep['drops']}")
  lines.append(f"- reengages (0->2): {ep['reengages']}")
  lines.append(f"- hysteresis_mps: {ep['hysteresis_mps']}")
  for tr in ep["transitions"]:
    lines.append(
      f"  - t={tr['t_s']}s bus={tr['bus']} {tr['prev']}->{tr['next']} at {tr['speed_mps']} m/s "
      + f"({tr['speed_mph']} mph), fault={tr['das_fault']} override={tr['driver_override']}"
    )
  lines.append("")
  lines.append("## LKAS_COMMAND (0xA6)")
  lines.append(f"- control bits by bus: {result['lk_control_bits']}")
  lines.append(f"- active frames by bus: {result['lk_active_frames']}")
  ref = result["low_speed_refusal"]
  lines.append(
    f"- low-speed refusals (<{ref['speed_threshold_mps']} m/s, |cmd|>{ref['torque_threshold']}): "
    + f"{ref['refused']}/{ref['frames']}, p50_abs_cmd={ref['p50_abs_cmd']}, act={ref['act_status_counts']}, "
    + f"das_fault={ref['das_fault_count']}, driver_override={ref['driver_override_count']}, "
    + f"auto_park={ref['auto_park_control_count']}"
  )
  lines.append("")
  lines.append("## DAS_5 / 0xA3 byte 3")
  a3 = result["a3"]
  lines.append(f"- payloads: {a3['payloads']}")
  lines.append(f"- prefix counts: {a3.get('prefix_counts', {})}")
  lines.append(f"- byte0 bit2 counts: {a3.get('bit2_counts', {})}")
  lines.append(f"- byte3 counts: {a3['byte3_counts']}")
  lines.append(f"- byte6 counts: {a3.get('byte6_counts', {})}, bit3={a3.get('byte6_bit3_counts', {})}")
  for st in a3.get("states", a3["byte3_states"]):
    lines.append(
      f"  - byte0=0x{st.get('byte0', 0):02x} bit2={st.get('byte0_bit2', -1)} byte3={st['byte3']} "
      + f"byte6=0x{st.get('byte6', 0):02x} bit3={st.get('byte6_bit3', -1)} "
      + f"n={st['count']} t={st.get('first_t_s')}..{st.get('last_t_s')} speed={st['speed']} "
      + f"gears={st['gears']} brake={st['brake_fraction']} eps3={st['eps3_activation_counts']} "
      + f"lk={st.get('lk_control_bits', {})}"
    )
  lines.append(f"- byte3 transitions: {len(a3['byte3_transitions'])}")
  lines.append("")
  lines.append("## Candidate companion bits")
  if not result["candidate_bits"]:
    lines.append("- none")
  for c in result["candidate_bits"][:20]:
    lines.append(
      f"  - {c['message']} ({c['address']}) bus{c['bus']} byte {c['byte']} bit {c['bit']}: "
      + f"changes={c['changes']} eps_hits={c['eps3_transition_hits']} low_speed={c['low_speed_changes']} "
      + f"standstill={c['standstill_changes']} gear={c['gear_change_hits']}"
    )
  return "\n".join(lines)


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("inputs", nargs="+", help="rlog.zst path(s), route, or route/segment identifiers")
  parser.add_argument("--format", choices=("markdown", "json"), default="markdown")
  parser.add_argument("--output", type=Path, help="write summary to this file instead of stdout")
  parser.add_argument("--max-speed-mps", type=float, default=DEFAULT_MAX_SPEED_MPS)
  args = parser.parse_args()

  frames, states = read_log(args.inputs)
  result = analyze_frames(frames, states, max_speed_mps=args.max_speed_mps)
  if args.format == "json":
    text = json.dumps(result, indent=2, sort_keys=True)
  else:
    text = render_markdown(result, args.inputs)
  if args.output:
    args.output.write_text(text + "\n", encoding="utf-8")
  else:
    print(text)


if __name__ == "__main__":
  main()
