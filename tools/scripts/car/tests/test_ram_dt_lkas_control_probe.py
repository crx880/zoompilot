import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ram_dt_lkas_control_probe import build_lkas_probe_frame, decode_frame, is_parked
from opendbc.can import CANPacker
from opendbc.can.dbc import DBC

DBC_NAME = "chrysler_ram_dt_generated"


def test_build_probe_frame_is_zero_torque_and_bounded_control_bit():
  packer = CANPacker(DBC_NAME)
  dbc = DBC(DBC_NAME)
  for bit in (0, 2, 3, 4):
    addr, dat, bus = build_lkas_probe_frame(packer, bit)
    decoded = decode_frame(dbc, addr, dat)
    assert addr == 0xA6 and bus == 0
    assert decoded["STEERING_TORQUE"] == 0
    assert decoded["LKAS_CONTROL_BIT"] == bit
  try:
    build_lkas_probe_frame(packer, 5)
  except ValueError:
    pass
  else:
    raise AssertionError("non-probe control bit must be rejected")


def test_is_parked_requires_p_and_zero_speed():
  packer = CANPacker(DBC_NAME)
  dbc = DBC(DBC_NAME)
  speed_p = packet = None
  for name, values in (("ESP_8", {"Vehicle_Speed": 0.0}), ("Transmission_Status", {"Gear_State": 0})):
    addr_pack, dat, _ = packer.make_can_msg(name, 0, values)
    if addr_pack == 0x79:
      speed_p = dat
    else:
      packet = dat
  assert is_parked(dbc, bytes(speed_p), bytes(packet))
  _, moving, _ = packer.make_can_msg("ESP_8", 0, {"Vehicle_Speed": 1.0})
  assert not is_parked(dbc, bytes(moving), bytes(packet))
