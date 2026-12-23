import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from chrysler_read_only_diag import _b1_crc_candidates, diff_captures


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


def test_b1_crc_candidates_detects_b1_codes_and_raw_bytes():
  dtcs = [
    {"code": "B1001", "raw_hex": "810100"},
    {"code": "U0100", "raw_hex": "c10100"},
    {"code": "P0000", "raw_hex": "00b100"},
  ]
  found = _b1_crc_candidates(dtcs)
  assert [d["code"] for d in found] == ["B1001", "P0000"]
