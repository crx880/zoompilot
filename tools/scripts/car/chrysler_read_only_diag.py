#!/usr/bin/env python3
"""Read-only DASM/EPS UDS diagnostics for RAM DT with an OBD2 SGW bypass.

Queries DASM/fwdRadar (0x753, response 0x4d3 with rx offset -0x280) and EPS
(0x75a, response 0x4da with rx offset -0x280) over OBD2 on bus 0 using:
  - TesterPresent (0x3E)
  - ReadDTCInformation (0x19)
  - ReadDataByIdentifier (0x22)

The capture includes DTCs, SW/HW/calibration identifiers, and variant-coding
candidate DIDs. Save it with --save-json and compare two captures with
--diff baseline.json candidate.json. This script never writes firmware or
coding data; --clear-dtc is the only write-like action and must be requested
explicitly.
"""
import argparse
import json
import subprocess
import sys
from datetime import UTC, datetime
from pathlib import Path

from opendbc.car import uds
from opendbc.car.structs import CarParams
from opendbc.car.uds import (
  DATA_IDENTIFIER_TYPE, DTC_GROUP_TYPE, DTC_REPORT_TYPE, DTC_STATUS_MASK_TYPE, SESSION_TYPE,
  UdsClient, get_dtc_num_as_str, get_dtc_status_names,
)

DEFAULT_DASM = 0x753
DEFAULT_EPS = 0x75A
DEFAULT_RX_OFFSET = -0x280
DEFAULT_DIDS = (
  0xF111, 0xF132, 0xF170, 0xF180, 0xF181, 0xF182, 0xF183, 0xF184, 0xF185, 0xF186,
  0xF187, 0xF188, 0xF189, 0xF18A, 0xF18C, 0xF190, 0xF191, 0xF192, 0xF193, 0xF194,
  0xF195, 0xF197, 0xD100, 0xD111, 0xF1A0, 0xF1A1, 0xF1A2, 0xF1A3,
)
PROBE_DIDS = tuple(range(0xF100, 0xF200)) + (0x2000, 0xD100, 0xD111)
REDACTED_VIN = "<redacted VIN>"
KNOWN_DID_NAMES = {
  0xF111: "BOOT_OR_CHRYSLER_F111",
  0xF132: "CHRYSLER_SOFTWARE_VERSION",
  0xF170: "CHRYSLER_BOOT_F170",
  0xD100: "CHRYSLER_BOOT_D100",
  0xD111: "CHRYSLER_EPS_VOLTS_OR_CODING_CANDIDATE",
  0xF1A0: "VARIANT_CODING_CANDIDATE_F1A0",
  0xF1A1: "VARIANT_CODING_CANDIDATE_F1A1",
  0xF1A2: "VARIANT_CODING_CANDIDATE_F1A2",
  0xF1A3: "VARIANT_CODING_CANDIDATE_F1A3",
}


def _pandad_running():
  try:
    subprocess.check_output(["pidof", "pandad"], stderr=subprocess.DEVNULL)
    return True
  except (subprocess.CalledProcessError, FileNotFoundError):
    return False


def _client(panda, tx_addr, rx_offset, bus, timeout):
  return UdsClient(panda, tx_addr, rx_addr=uds.get_rx_addr_for_tx_addr(tx_addr, rx_offset), bus=bus, timeout=timeout)


def _did_name(did: int) -> str:
  if did in KNOWN_DID_NAMES:
    return KNOWN_DID_NAMES[did]
  try:
    return DATA_IDENTIFIER_TYPE(did).name
  except ValueError:
    return f"DID_0x{did:04X}"


def _tester_present(client):
  try:
    client.tester_present()
    return {"ok": True}
  except Exception as e:
    return {"ok": False, "error": str(e)}


def _read_dtcs(client):
  try:
    data = client.read_dtc_information(DTC_REPORT_TYPE.DTC_BY_STATUS_MASK, DTC_STATUS_MASK_TYPE.ALL)
  except Exception as e:
    return {"error": str(e), "status_availability": [], "records": []}
  if not data:
    return {"error": None, "status_availability": [], "records": []}
  records = []
  for i in range(1, len(data), 4):
    rec = data[i:i + 4]
    if len(rec) < 4:
      break
    records.append({
      "code": get_dtc_num_as_str(rec[:3]),
      "status": get_dtc_status_names(rec[3]),
      "status_byte": rec[3],
      "raw_hex": rec.hex(),
    })
  return {
    "error": None,
    "status_availability": get_dtc_status_names(data[0]),
    "records": records,
  }


def _read_dids(client, dids):
  out = {}
  for did in dids:
    key = f"0x{did:04X}"
    entry = {"name": _did_name(did)}
    try:
      payload = client.read_data_by_identifier(did)
    except Exception as e:
      entry["error"] = str(e)
      out[key] = entry
      continue
    entry["hex"] = payload.hex()
    entry["ascii"] = payload.decode("ascii", "replace").strip("\x00 ")
    entry["length"] = len(payload)
    out[key] = entry
  return out


def _u_code_records(dtcs):
  """Return all U-code records (Stellantis lost-message/CRC/plausibility faults)."""
  return [dtc for dtc in dtcs if str(dtc.get("code", "")).upper().startswith("U")]


def _redact_identifiers(identifiers, include_vin=False, vin_hex=None):
  """Return a copy with VIN-bearing DIDs redacted unless include_vin is set."""
  if vin_hex is None:
    vin_hex = (identifiers.get("0xF190") or {}).get("hex")
  vin_ascii = ""
  if vin_hex:
    try:
      vin_ascii = bytes.fromhex(vin_hex).decode("ascii", "ignore")
    except ValueError:
      vin_ascii = ""
  vin_fragment = vin_ascii[-7:] if len(vin_ascii) >= 7 else ""
  vin_fragment_hex = vin_fragment.encode("ascii").hex() if vin_fragment else ""
  out = {}
  for did, entry in identifiers.items():
    redacted = dict(entry)
    is_vin_did = str(did).upper() == "0XF190"
    payload_hex = str(redacted.get("hex", ""))
    payload_ascii = str(redacted.get("ascii", ""))
    same_as_vin = bool(
      (vin_hex and payload_hex == vin_hex)
      or (vin_fragment and (vin_fragment in payload_ascii or vin_fragment_hex in payload_hex))
    )
    if not include_vin and (is_vin_did or same_as_vin) and "hex" in redacted:
      redacted["redacted"] = True
      redacted["hex"] = REDACTED_VIN
      redacted["ascii"] = REDACTED_VIN
    out[did] = redacted
  return out


def _probe_dids(client, dids=PROBE_DIDS):
  """Scan read-only DIDs and keep positive 0x62 payloads plus error counts."""
  result = {
    "scanned": len(dids),
    "positive": {},
    "negative_or_unsupported": 0,
    "timeout": 0,
  }
  for did in dids:
    try:
      payload = client.read_data_by_identifier(did)
    except Exception as e:
      if "timeout" in str(e).lower():
        result["timeout"] += 1
      else:
        result["negative_or_unsupported"] += 1
      continue
    key = f"0x{did:04X}"
    result["positive"][key] = {
      "name": _did_name(did),
      "hex": payload.hex(),
      "ascii": payload.decode("ascii", "replace").strip("\x00 "),
      "length": len(payload),
    }
  return result


def _capture_ecu(panda, label, tx_addr, rx_offset, bus, dids, clear_dtc, timeout,
                 include_vin=False, probe=False, probe_timeout=0.25):
  rx_addr = uds.get_rx_addr_for_tx_addr(tx_addr, rx_offset)
  capture = {
    "label": label,
    "tx_addr": f"0x{tx_addr:03X}",
    "rx_addr": f"0x{rx_addr:03X}",
    "session": "EXTENDED_DIAGNOSTIC",
    "tester_present": None,
    "dtcs": None,
    "clear_dtc": None,
    "identifiers": {},
  }
  client = _client(panda, tx_addr, rx_offset, bus, timeout)
  try:
    client.diagnostic_session_control(SESSION_TYPE.EXTENDED_DIAGNOSTIC)
  except Exception as e:
    capture["session_error"] = str(e)
    return capture

  capture["tester_present"] = _tester_present(client)
  capture["dtcs"] = _read_dtcs(client)
  if clear_dtc:
    try:
      client.clear_diagnostic_information(DTC_GROUP_TYPE.ALL)
      capture["clear_dtc"] = {"attempted": True, "ok": True}
    except Exception as e:
      capture["clear_dtc"] = {"attempted": True, "ok": False, "error": str(e)}
  raw_identifiers = _read_dids(client, dids)
  raw_vin = (raw_identifiers.get("0xF190") or {}).get("hex")
  capture["identifiers"] = _redact_identifiers(raw_identifiers, include_vin=include_vin, vin_hex=raw_vin)
  if probe:
    probe_client = _client(panda, tx_addr, rx_offset, bus, probe_timeout)
    try:
      probe_client.diagnostic_session_control(SESSION_TYPE.EXTENDED_DIAGNOSTIC)
    except Exception as e:
      capture["did_probe"] = {"error": str(e)}
    else:
      probe_result = _probe_dids(probe_client)
      probe_result["positive"] = _redact_identifiers(probe_result["positive"], include_vin=include_vin, vin_hex=raw_vin)
      capture["did_probe"] = probe_result
  return capture


def _print_capture(ecu: dict):
  label = ecu["label"]
  if "session_error" in ecu:
    print(f"\n[{label}] extended session unavailable: {ecu['session_error']}")
    return
  print(f"\n[{label}] tx={ecu['tx_addr']} rx={ecu['rx_addr']} session={ecu['session']}")
  tp = ecu.get("tester_present") or {}
  print(f"  TesterPresent: {'ok' if tp.get('ok') else tp.get('error', 'unavailable')}")
  dtcs = ecu.get("dtcs") or {}
  print("  DTCs:")
  if dtcs.get("error"):
    print(f"    unavailable: {dtcs['error']}")
  elif not dtcs.get("records"):
    print("    (empty)")
  else:
    availability = dtcs.get("status_availability", [])
    if availability:
      print("    status availability:", " ".join(availability))
    for rec in dtcs["records"]:
      print(f"    {rec['code']} {' '.join(rec['status'])}  raw={rec['raw_hex']}")
  u_codes = _u_code_records(dtcs.get("records", []))
  print(f"  U-code summary ({len(u_codes)}):")
  for rec in u_codes:
    print(f"    {rec['code']} {' '.join(rec['status'])}  raw={rec['raw_hex']}")
  clear = ecu.get("clear_dtc")
  if clear:
    print(f"  DTC clear: {'ok' if clear.get('ok') else clear.get('error')}")
  print("  identifiers:")
  for did, entry in ecu.get("identifiers", {}).items():
    if "error" in entry:
      print(f"    {did} ({entry['name']}): unavailable ({entry['error']})")
    else:
      print(f"    {did} ({entry['name']}): {entry['hex']}  {entry.get('ascii', '')}")
  probe = ecu.get("did_probe")
  if probe:
    print("  DID probe:")
    if probe.get("error"):
      print(f"    unavailable: {probe['error']}")
    else:
      print(f"    scanned={probe.get('scanned')} positive={len(probe.get('positive', {}))} "
            + f"negative={probe.get('negative_or_unsupported')} timeout={probe.get('timeout')}")
      for did, entry in probe.get("positive", {}).items():
        print(f"    {did} ({entry['name']}): {entry['hex']}  {entry.get('ascii', '')}")


def diff_captures(baseline: dict, candidate: dict) -> dict:
  """Compare two saved diagnostic JSON captures by ECU and DID."""
  b_ecus = baseline.get("ecus", {}) if isinstance(baseline, dict) else {}
  c_ecus = candidate.get("ecus", {}) if isinstance(candidate, dict) else {}
  differences = []
  for ecu in sorted(set(b_ecus) | set(c_ecus)):
    b_ids = (b_ecus.get(ecu) or {}).get("identifiers", {}) or {}
    c_ids = (c_ecus.get(ecu) or {}).get("identifiers", {}) or {}
    for did in sorted(set(b_ids) | set(c_ids)):
      b = b_ids.get(did)
      c = c_ids.get(did)
      if b is not None and c is not None:
        b_hex = b.get("hex")
        c_hex = c.get("hex")
        if b_hex == c_hex:
          continue
        differences.append({
          "ecu": ecu,
          "did": did,
          "name": (c or b or {}).get("name", ""),
          "status": "changed",
          "baseline_hex": b_hex,
          "candidate_hex": c_hex,
          "baseline_ascii": b.get("ascii", ""),
          "candidate_ascii": c.get("ascii", ""),
        })
      elif b is not None:
        differences.append({
          "ecu": ecu,
          "did": did,
          "name": b.get("name", ""),
          "status": "missing_in_candidate",
          "baseline_hex": b.get("hex"),
          "candidate_hex": None,
          "baseline_ascii": b.get("ascii", ""),
          "candidate_ascii": None,
        })
      else:
        differences.append({
          "ecu": ecu,
          "did": did,
          "name": (c or {}).get("name", ""),
          "status": "missing_in_baseline",
          "baseline_hex": None,
          "candidate_hex": c.get("hex"),
          "baseline_ascii": None,
          "candidate_ascii": c.get("ascii", ""),
        })
  return {"differences": differences}


def _print_diff(diff: dict):
  differences = diff.get("differences", [])
  if not differences:
    print("No identifier differences.")
    return
  for d in differences:
    print(f"{d['ecu']} {d['did']} ({d['name']}) [{d['status']}]:")
    print(f"  baseline:  {d.get('baseline_hex')}  {d.get('baseline_ascii') or ''}")
    print(f"  candidate: {d.get('candidate_hex')}  {d.get('candidate_ascii') or ''}")


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--bus", type=int, default=0)
  parser.add_argument("--dasm", type=lambda x: int(x, 0), default=DEFAULT_DASM)
  parser.add_argument("--eps", type=lambda x: int(x, 0), default=DEFAULT_EPS)
  parser.add_argument("--rx-offset", type=lambda x: int(x, 0), default=DEFAULT_RX_OFFSET)
  parser.add_argument("--did", type=lambda x: int(x, 0), action="append", dest="dids")
  parser.add_argument("--timeout", type=float, default=1.0, help="UDS response timeout in seconds")
  parser.add_argument("--include-vin", action="store_true", help="keep raw VIN instead of redacting 0xF190/aliases")
  parser.add_argument("--probe-dids", action="store_true", help="read-only scan of FCA/Stellantis F100-F1FF, 2000, D100 candidates")
  parser.add_argument("--probe-ecu", choices=("eps", "dasm", "both"), default="eps", help="ECU to scan with --probe-dids")
  parser.add_argument("--probe-timeout", type=float, default=0.25, help="short read timeout for --probe-dids")
  parser.add_argument("--save-json", type=Path, help="save full DTC/DID capture as JSON")
  parser.add_argument("--diff", nargs=2, metavar=("BASELINE_JSON", "CANDIDATE_JSON"), help="compare two saved JSON captures")
  parser.add_argument("--clear-dtc", action="store_true", help="clear DTCs after reading them")
  args = parser.parse_args()

  if args.diff:
    baseline = json.loads(Path(args.diff[0]).read_text(encoding="utf-8"))
    candidate = json.loads(Path(args.diff[1]).read_text(encoding="utf-8"))
    _print_diff(diff_captures(baseline, candidate))
    return

  if _pandad_running():
    print("pandad is running; stop openpilot/pandad before using the SGW bypass (aborted)")
    sys.exit(1)

  from panda import Panda

  panda = Panda()
  panda.set_safety_mode(CarParams.SafetyModel.elm327)
  dids = tuple(dict.fromkeys(args.dids)) if args.dids else DEFAULT_DIDS
  capture = {
    "generated_at": datetime.now(UTC).isoformat(),
    "bus": args.bus,
    "rx_offset": args.rx_offset,
    "include_vin": args.include_vin,
    "dids": [f"0x{d:04X}" for d in dids],
    "ecus": {},
    "u_codes": [],
  }

  for label, tx_addr in (("DASM/fwdRadar", args.dasm), ("EPS", args.eps)):
    probe = args.probe_dids and (
      args.probe_ecu == "both"
      or (args.probe_ecu == "eps" and label == "EPS")
      or (args.probe_ecu == "dasm" and label == "DASM/fwdRadar")
    )
    ecu = _capture_ecu(panda, label, tx_addr, args.rx_offset, args.bus, dids, args.clear_dtc, args.timeout,
                       include_vin=args.include_vin, probe=probe, probe_timeout=args.probe_timeout)
    capture["ecus"][label] = ecu
    _print_capture(ecu)
    for rec in _u_code_records((ecu.get("dtcs") or {}).get("records", [])):
      capture["u_codes"].append({"ecu": label, **rec})

  print(f"\nU-code summary ({len(capture['u_codes'])}):")
  for rec in capture["u_codes"]:
    print(f"  {rec['ecu']} {rec['code']} {' '.join(rec['status'])} raw={rec['raw_hex']}")
  if args.save_json:
    args.save_json.write_text(json.dumps(capture, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(f"Saved JSON capture: {args.save_json}")


if __name__ == "__main__":
  main()
