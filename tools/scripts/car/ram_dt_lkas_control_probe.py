#!/usr/bin/env python3
"""Parked/bench-only zero-torque LKAS_CONTROL_BIT probe for RAM DT.

This tool sends ONLY LKAS_COMMAND frames with STEERING_TORQUE=0 using the
unmodified production Chrysler panda safety mode. It is intended for a parked
truck (P, vEgo=0) or an isolated bench to observe whether EPS_3 changes state
for LKAS_CONTROL_BIT=3 (ABSD) or 4 (TJA). It never sends nonzero torque, never
spoofs speed, and never writes UDS/coding.
"""
import argparse
import json
import math
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC
from opendbc.car.structs import CarParams

DBC_NAME = "chrysler_ram_dt_generated"
EPS_3 = 0xA4
EPS_2 = 0x31
ESP_8 = 0x79
TRANSMISSION_STATUS = 0x93
LKAS_COMMAND = 0xA6


def decode_frame(dbc, address: int, dat: bytes) -> dict[str, float]:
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


def is_parked(dbc, speed_raw: bytes | None, gear_raw: bytes | None) -> bool:
  if speed_raw is None or gear_raw is None or len(speed_raw) < 8 or len(gear_raw) < 8:
    return False
  speed = decode_frame(dbc, ESP_8, speed_raw).get("Vehicle_Speed", math.nan)
  gear = decode_frame(dbc, TRANSMISSION_STATUS, gear_raw).get("Gear_State", math.nan)
  return speed <= 0.001 and gear == 0  # P


def build_lkas_probe_frame(packer: CANPacker, control_bit: int) -> tuple[int, bytes, int]:
  """Build a zero-torque LKAS_COMMAND for the requested control bit."""
  if control_bit not in (0, 2, 3, 4):
    raise ValueError(f"unsupported probe LKAS_CONTROL_BIT: {control_bit}")
  addr, dat, bus = packer.make_can_msg("LKAS_COMMAND", 0, {"STEERING_TORQUE": 0, "LKAS_CONTROL_BIT": control_bit})
  return int(addr), bytes(dat), int(bus)


def _pandad_running() -> bool:
  try:
    subprocess.check_output(["pidof", "pandad"], stderr=subprocess.DEVNULL)
    return True
  except (subprocess.CalledProcessError, FileNotFoundError):
    return False


def _collect(dbc, panda, packer, bit: int, duration_s: float, dt_s: float = 0.02):
  end = time.monotonic() + duration_s
  speed_raw = None
  gear_raw = None
  eps3 = []
  eps2 = []
  sent = 0
  returned = Counter()
  rejected = Counter()
  while time.monotonic() < end:
    now = time.monotonic()
    panda.can_send(*build_lkas_probe_frame(packer, bit))
    sent += 1
    for addr, data, src in panda.can_recv() or []:
      data = bytes(data)
      if addr == ESP_8 and src == 0:
        speed_raw = data
      elif addr == TRANSMISSION_STATUS and src == 0:
        gear_raw = data
      elif addr == EPS_3 and src == 0 and len(data) == 8:
        eps3.append((now, decode_frame(dbc, EPS_3, data)))
      elif addr == EPS_2 and src == 0 and len(data) == 8:
        eps2.append((now, decode_frame(dbc, EPS_2, data)))
      elif addr == LKAS_COMMAND:
        d = decode_frame(dbc, LKAS_COMMAND, data) if len(data) == 8 else {}
        if src == 128:
          returned[(int(d.get("LKAS_CONTROL_BIT", -1)), int(d.get("STEERING_TORQUE", 0)))] += 1
        elif src >= 192:
          rejected[(int(d.get("LKAS_CONTROL_BIT", -1)), int(d.get("STEERING_TORQUE", 0)))] += 1
    time.sleep(max(0.0, dt_s - (time.monotonic() - now)))
  return speed_raw, gear_raw, eps3, eps2, sent, returned, rejected


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--bits", default="3,4", help="comma-separated LKAS control bits to probe with zero torque")
  parser.add_argument("--hold-s", type=float, default=0.8, help="duration of each zero-torque bit probe")
  parser.add_argument("--confirm-parked", action="store_true", help="required guard: vehicle is parked in P at zero speed")
  parser.add_argument("--save-json", type=Path, help="save observation JSON")
  args = parser.parse_args()

  if not args.confirm_parked:
    parser.error("--confirm-parked is required; this is a parked/bench-only zero-torque probe")
  bits = [int(x) for x in args.bits.split(",") if x.strip()]
  if any(b not in (0, 2, 3, 4) for b in bits):
    parser.error("bits must be selected from 0,2,3,4")
  if _pandad_running():
    print("pandad is running; stop openpilot/pandad before probing (aborted)")
    sys.exit(1)

  from panda import Panda

  panda = Panda()
  panda.set_safety_mode(CarParams.SafetyModel.chrysler, 1)  # RAM_DT production safety, unchanged
  time.sleep(0.2)
  panda.can_recv()

  dbc = DBC(DBC_NAME)
  packer = CANPacker(DBC_NAME)
  # Guard: verify parked/P from live bus-0 CAN before transmitting any probe frame.
  speed_raw = gear_raw = None
  end = time.monotonic() + 0.8
  while time.monotonic() < end:
    for addr, data, src in panda.can_recv() or []:
      if src == 0 and addr == ESP_8:
        speed_raw = bytes(data)
      elif src == 0 and addr == TRANSMISSION_STATUS:
        gear_raw = bytes(data)
    time.sleep(0.01)
  if not is_parked(dbc, speed_raw, gear_raw):
    print("vehicle is not confirmed parked (P, vEgo=0); aborting before transmit")
    sys.exit(1)

  result = {
    "safety_mode": "chrysler",
    "safety_param": 1,
    "confirmed_parked": True,
    "bits": {},
  }
  for bit in bits:
    speed_raw, gear_raw, eps3, eps2, sent, returned, rejected = _collect(dbc, panda, packer, bit, args.hold_s)
    if not is_parked(dbc, speed_raw, gear_raw):
      print(f"parked guard lost during bit {bit}; stopping")
      result["aborted"] = f"parked guard lost at bit {bit}"
      break
    act = Counter(str(int(round(d.get("Activation_Status", -1)))) for _, d in eps3)
    fault = sum(1 for _, d in eps3 if int(round(d.get("DASM_FAULT", 0))) == 1)
    override = sum(1 for _, d in eps3 if int(round(d.get("Driver_Override", 0))) == 1)
    lkas_states = Counter(str(int(round(d.get("LKAS_STATE", -1)))) for _, d in eps2)
    result["bits"][str(bit)] = {
      "sent_frames": sent,
      "returned_tx_counts": {f"bit={k[0]},torque={k[1]}": v for k, v in returned.items()},
      "rejected_tx_counts": {f"bit={k[0]},torque={k[1]}": v for k, v in rejected.items()},
      "eps3_frames": len(eps3),
      "eps3_activation_counts": dict(act),
      "eps3_dasm_fault_count": fault,
      "eps3_driver_override_count": override,
      "eps2_lkas_state_counts": dict(lkas_states),
    }
    print(f"bit {bit}: sent={sent} returned={dict(returned)} rejected={dict(rejected)} "
          + f"eps3_act={dict(act)} fault={fault} override={override} eps2_lkas={dict(lkas_states)}")

  if args.save_json:
    args.save_json.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(f"Saved probe JSON: {args.save_json}")


if __name__ == "__main__":
  main()
