import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from analyze_ram_dt_lowspeed import analyze_frames, decode_frame, render_markdown
from opendbc.can import CANPacker
from opendbc.can.dbc import DBC

DBC_NAME = "chrysler_ram_dt_generated"


def _pack(name, values, bus=0):
  packer = CANPacker(DBC_NAME)
  addr, dat, _ = packer.make_can_msg(name, bus, values)
  return bus, addr, bytes(dat)


def test_decode_frame_reads_eps3_and_lkas_command():
  dbc = DBC(DBC_NAME)
  bus, addr, dat = _pack("EPS_3", {"Activation_Status": 2, "DASM_FAULT": 0, "Driver_Override": 0, "Hands_on_Wheel": 1})
  decoded = decode_frame(dbc, addr, dat)
  assert bus == 0
  assert decoded["Activation_Status"] == 2
  assert decoded["DASM_FAULT"] == 0
  assert decoded["Driver_Override"] == 0
  assert decoded["Hands_on_Wheel"] == 1

  _, addr, dat = _pack("LKAS_COMMAND", {"STEERING_TORQUE": 127, "LKAS_CONTROL_BIT": 2})
  decoded = decode_frame(dbc, addr, dat)
  assert decoded["LKAS_CONTROL_BIT"] == 2
  assert abs(decoded["STEERING_TORQUE"] - 127) < 1e-6


def test_analyze_frames_reports_eps_transitions_refusal_and_a3_states():
  frames = []
  states = []

  def add_frame(t_s, name, values, bus=0):
    b, addr, dat = _pack(name, values, bus)
    frames.append((int(t_s * 1e9), b, addr, dat))

  def add_raw(t_s, bus, addr, hex_payload):
    frames.append((int(t_s * 1e9), bus, addr, bytes.fromhex(hex_payload)))

  t0, t1, t2, t3 = 0.0, 1.0, 2.0, 3.0
  states.extend([
    (int(t0 * 1e9), 1.0, "drive", False, False),
    (int(t1 * 1e9), 2.85, "drive", False, False),
    (int(t2 * 1e9), 2.70, "drive", True, False),
    (int(t3 * 1e9), 2.50, "drive", True, False),
  ])

  add_frame(t0, "EPS_3", {"Activation_Status": 0, "DASM_FAULT": 0, "Driver_Override": 0, "Hands_on_Wheel": 0})
  add_frame(t0, "LKAS_COMMAND", {"STEERING_TORQUE": 150, "LKAS_CONTROL_BIT": 2})
  add_frame(t0, "EPS_2", {"AUTO_PARK_HAS_CONTROL_2": 0})
  add_raw(t0, 2, 0xA3, "1c000000")

  add_frame(t1, "EPS_3", {"Activation_Status": 2, "DASM_FAULT": 0, "Driver_Override": 0, "Hands_on_Wheel": 1})
  add_frame(t1, "LKAS_COMMAND", {"STEERING_TORQUE": 0, "LKAS_CONTROL_BIT": 0})
  add_raw(t1, 2, 0xA3, "1c000001")

  add_frame(t2, "EPS_3", {"Activation_Status": 0, "DASM_FAULT": 0, "Driver_Override": 0, "Hands_on_Wheel": 0})

  add_frame(t3, "EPS_3", {"Activation_Status": 0, "DASM_FAULT": 0, "Driver_Override": 0, "Hands_on_Wheel": 0})
  add_frame(t3, "LKAS_COMMAND", {"STEERING_TORQUE": 150, "LKAS_CONTROL_BIT": 2})
  add_frame(t3, "EPS_2", {"AUTO_PARK_HAS_CONTROL_2": 0})
  add_raw(t3, 2, 0xA3, "1c000002")

  result = analyze_frames(frames, states)
  ep = result["eps3"]
  assert ep["drop_speeds_mps"] == [2.7]
  assert ep["reengage_speeds_mps"] == [2.85]
  assert len(ep["transitions"]) == 2
  assert result["lk_control_bits"]["0"] == {"0": 1, "2": 2}
  assert result["low_speed_refusal"]["frames"] == 2
  assert result["low_speed_refusal"]["refused"] == 2
  assert result["low_speed_refusal"]["p50_abs_cmd"] == 150.0
  assert result["a3"]["payloads"]["1c000000"] == 1
  assert result["a3"]["byte3_counts"] == {"0": 1, "1": 1, "2": 1}
  assert "EPS_3" in render_markdown(result)


def test_analyze_a3_decodes_bit2_and_byte3_states():
  frames = []
  states = [
    (0, 0.0, "park", True, False),
    (1_000_000_000, 2.80, "drive", False, False),
    (2_000_000_000, 2.90, "drive", False, False),
  ]
  for t_ns, payload in (
    (0, "18000000000000ff"),
    (1_000_000_000, "1c000000000008ff"),
    (2_000_000_000, "1c000003000008ff"),
  ):
    frames.append((t_ns, 2, 0xA3, bytes.fromhex(payload)))

  result = analyze_frames(frames, states)
  a3 = result["a3"]
  assert a3["prefix_counts"] == {"18000000": 1, "1c000000": 1, "1c000003": 1}
  assert a3["bit2_counts"] == {"0": 1, "1": 2}
  assert a3["byte3_counts"] == {"0": 2, "3": 1}
  assert a3["byte6_counts"] == {"0": 1, "8": 2}
  assert a3["byte6_bit3_counts"] == {"0": 1, "1": 2}
  by_state = {(s["byte0_bit2"], s["byte3"]): s for s in a3["states"]}
  assert by_state[(0, 0)]["count"] == 1
  assert by_state[(1, 0)]["gears"] == {"drive": 1}
  assert by_state[(1, 3)]["speed"]["median_mps"] == 2.9
  assert by_state[(1, 3)]["dbc"] == {"FCW_STATE": 1, "SET_SPEED_KPH": 3}
  assert by_state[(1, 3)]["byte6"] == 8
  assert by_state[(1, 3)]["byte6_bit3"] == 1
  assert by_state[(0, 0)]["first_t_s"] == 0.0
  assert len(a3["byte3_transitions"]) == 2
  assert a3["byte3_transitions"][0]["prev_bit2"] == 0
  assert a3["byte3_transitions"][0]["next_bit2"] == 1
  assert a3["byte3_transitions"][0]["prev_byte6"] == 0
  assert a3["byte3_transitions"][0]["next_byte6"] == 8
  assert a3["byte3_transitions"][0]["prev_bit3"] == 0
  assert a3["byte3_transitions"][0]["next_bit3"] == 1
  assert a3["byte3_transitions"][1]["next_byte3"] == 3
