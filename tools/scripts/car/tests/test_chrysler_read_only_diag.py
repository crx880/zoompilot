import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from chrysler_read_only_diag import _redact_identifiers, _u_code_records, diff_captures


def test_diff_captures_reports_changed_and_missing_dids():
  baseline = {
    "ecus": {
      "EPS": {
        "identifiers": {
          "0xF187": {"name": "PART", "hex": "1234", "ascii": "12.4"},
          "0xF188": {"name": "SW", "hex": "aaaa", "ascii": "old"},
          "0xF1A0": {"name": "VARIANT", "hex": "01", "ascii": ""},
        },
      },
    },
  }
  candidate = {
    "ecus": {
      "EPS": {
        "identifiers": {
          "0xF187": {"name": "PART", "hex": "1234", "ascii": "12.4"},
          "0xF188": {"name": "SW", "hex": "bbbb", "ascii": "new"},
          "0xF1A1": {"name": "VARIANT2", "hex": "02", "ascii": ""},
        },
      },
    },
  }
  diff = diff_captures(baseline, candidate)
  by_did = {d["did"]: d for d in diff["differences"]}
  assert by_did["0xF188"]["status"] == "changed"
  assert by_did["0xF188"]["baseline_hex"] == "aaaa"
  assert by_did["0xF188"]["candidate_hex"] == "bbbb"
  assert by_did["0xF1A0"]["status"] == "missing_in_candidate"
  assert by_did["0xF1A1"]["status"] == "missing_in_baseline"
  assert "0xF187" not in by_did


def test_u_code_records_reports_all_stellantis_u_codes():
  dtcs = [
    {"code": "C14a692", "raw_hex": "54a69228"},
    {"code": "U040100", "raw_hex": "c4010020"},
    {"code": "U148a00", "raw_hex": "d48a0020"},
    {"code": "P000000", "raw_hex": "00000050"},
  ]
  assert [d["code"] for d in _u_code_records(dtcs)] == ["U040100", "U148a00"]


def test_redact_identifiers_hides_vin_by_default_and_keeps_alias_redacted():
  vin = "314336535246484d384e4e343431353239"
  identifiers = {
    "0xF190": {"name": "VIN", "hex": vin, "ascii": "1C6SRFHM8NN441529", "length": 17},
    "0xF1A0": {"name": "VARIANT", "hex": vin, "ascii": "1C6SRFHM8NN441529", "length": 17},
    "0xF132": {"name": "SW", "hex": "36383535323738384143", "ascii": "68552788AC", "length": 10},
    "0xF113": {"name": "VIN_FRAGMENT", "hex": "ff3835323533393641424e343431353239", "ascii": "\xff8525396ABN441529", "length": 16},
  }
  redacted = _redact_identifiers(identifiers)
  assert redacted["0xF190"]["redacted"] is True
  assert redacted["0xF190"]["hex"] == "<redacted VIN>"
  assert redacted["0xF190"]["ascii"] == "<redacted VIN>"
  assert redacted["0xF1A0"]["redacted"] is True
  assert redacted["0xF113"]["redacted"] is True
  assert redacted["0xF113"]["hex"] == "<redacted VIN>"
  assert redacted["0xF132"] == identifiers["0xF132"]
  assert identifiers["0xF190"]["hex"] == vin

  raw = _redact_identifiers(identifiers, include_vin=True)
  assert raw["0xF190"]["hex"] == vin
  assert "redacted" not in raw["0xF190"]
