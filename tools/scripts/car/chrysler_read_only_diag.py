#!/usr/bin/env python3
"""Read-only DASM/EPS UDS diagnostics for RAM DT with an OBD2 SGW bypass.

Default addresses match the RAM DT fingerprint table:
  fwdRadar / DASM: 0x753 (response 0x4d3 with rx offset -0x280)
  EPS:             0x75a (response 0x4da with rx offset -0x280)

Pass --clear-dtc only when you intentionally want to clear DASM/EPS DTCs.
This script never writes firmware or coding data.
"""
import argparse
import subprocess
import sys

from opendbc.car import uds
from opendbc.car.structs import CarParams
from opendbc.car.uds import (
  DTC_GROUP_TYPE, DTC_REPORT_TYPE, DTC_STATUS_MASK_TYPE, SESSION_TYPE,
  UdsClient, get_dtc_num_as_str, get_dtc_status_names,
)
from panda import Panda

DEFAULT_DASM = 0x753
DEFAULT_EPS = 0x75A
DEFAULT_RX_OFFSET = -0x280
DEFAULT_DIDS = (0xF187, 0xF188, 0xF189, 0xF191, 0xF132, 0xF194)


def _pandad_running():
  try:
    subprocess.check_output(["pidof", "pandad"], stderr=subprocess.DEVNULL)
    return True
  except (subprocess.CalledProcessError, FileNotFoundError):
    return False


def _client(panda, tx_addr, rx_offset, bus):
  return UdsClient(panda, tx_addr, rx_addr=uds.get_rx_addr_for_tx_addr(tx_addr, rx_offset), bus=bus, timeout=1)


def _print_dtcs(client, label):
  print(f"\n[{label}] DTCs")
  try:
    data = client.read_dtc_information(DTC_REPORT_TYPE.DTC_BY_STATUS_MASK, DTC_STATUS_MASK_TYPE.ALL)
  except Exception as e:
    print(f"  unavailable: {e}")
    return
  if not data:
    print("  (empty)")
    return
  print("  status availability:", " ".join(get_dtc_status_names(data[0])))
  for i in range(1, len(data), 4):
    rec = data[i:i + 4]
    if len(rec) < 4:
      break
    print(f"  {get_dtc_num_as_str(rec[:3])} {' '.join(get_dtc_status_names(rec[3]))}")


def _print_dids(client, label, dids):
  print(f"\n[{label}] identifiers")
  for did in dids:
    try:
      payload = client.read_data_by_identifier(did)
    except Exception as e:
      print(f"  0x{did:04X}: unavailable ({e})")
      continue
    text = payload.decode("ascii", "replace").strip("\x00 ")
    print(f"  0x{did:04X}: {payload.hex()}  {text}")


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--bus", type=int, default=0)
  parser.add_argument("--dasm", type=lambda x: int(x, 0), default=DEFAULT_DASM)
  parser.add_argument("--eps", type=lambda x: int(x, 0), default=DEFAULT_EPS)
  parser.add_argument("--rx-offset", type=lambda x: int(x, 0), default=DEFAULT_RX_OFFSET)
  parser.add_argument("--did", type=lambda x: int(x, 0), action="append", dest="dids")
  parser.add_argument("--clear-dtc", action="store_true", help="clear DTCs after reading them")
  args = parser.parse_args()

  if _pandad_running():
    print("pandad is running; stop openpilot/pandad before using the SGW bypass (aborted)")
    sys.exit(1)

  panda = Panda()
  panda.set_safety_mode(CarParams.SafetyModel.elm327)
  dids = tuple(args.dids) if args.dids else DEFAULT_DIDS

  for label, tx_addr in (("DASM/fwdRadar", args.dasm), ("EPS", args.eps)):
    client = _client(panda, tx_addr, args.rx_offset, args.bus)
    try:
      client.diagnostic_session_control(SESSION_TYPE.EXTENDED_DIAGNOSTIC)
    except Exception as e:
      print(f"\n[{label}] extended session unavailable: {e}")
      continue
    _print_dtcs(client, label)
    if args.clear_dtc:
      try:
        client.clear_diagnostic_information(DTC_GROUP_TYPE.ALL)
        print("  DTCs cleared")
      except Exception as e:
        print(f"  clear failed: {e}")
    _print_dids(client, label, dids)


if __name__ == "__main__":
  main()
