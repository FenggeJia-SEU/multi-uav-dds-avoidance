"""Boundary cases adopted from the member's C++ replay, using main's contract."""
import csv
import importlib.util
import os
import tempfile
import unittest
import warnings
from pathlib import Path

SPEC = importlib.util.spec_from_file_location("csv_gateway", Path(__file__).resolve().parents[1] / "gateway.py")
gateway = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(gateway)


class CsvValidationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = os.path.join(self.temp.name, "replay.csv")
        self.row = {key: "0" for key in gateway.CSV_REQUIRED_COLUMNS}
        self.row.update(timestamp_ms="1000", uav_id="1", planner="UNKNOWN",
                        mode="255", conflict="255", state_age_ms="301",
                        target_east_m="-999", target_north_m="-999", target_up_m="-999",
                        tcpa_s="-1", dcpa_m="-1", min_separation_m="-1", drop="-1", compute_time_ms="-1")

    def write(self, rows, fields=None):
        # Reordered columns and BOM remain supported (unlike the old C++ reader).
        with open(self.path, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=fields or sorted(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    def source(self):
        return gateway.CsvReplaySource(gateway.SnapshotHub(), self.path, 100, 1, False,
                                       gateway.safety_envelope(), stale_after_ms=300)

    def test_duplicate_identity_is_rejected_even_if_rows_are_identical(self):
        for second in (self.row, dict(self.row, pos_east_m="99")):
            self.write([self.row, second])
            with self.assertRaisesRegex(ValueError, r"row 3: duplicate timestamp_ms/uav_id.*first at row 2"):
                self.source()

    def test_nonadjacent_duplicate_is_not_hidden_by_sorting(self):
        self.write([self.row, dict(self.row, timestamp_ms="1100"), self.row])
        with self.assertRaisesRegex(ValueError, r"row 4: duplicate timestamp_ms/uav_id"):
            self.source()

    def test_multiple_uavs_per_frame_and_distinct_times_are_valid(self):
        self.write([self.row, dict(self.row, uav_id="2"), dict(self.row, timestamp_ms="1100")])
        source = self.source()
        self.assertEqual([1, 2], [u["uav_id"] for u in source.make_snapshot(0)["uavs"]])
        self.assertEqual(2, len(source.make_snapshot(1)["uavs"]))

    def test_out_of_order_is_sorted_with_an_explicit_warning(self):
        self.write([dict(self.row, timestamp_ms="1100"), self.row])
        with self.assertWarnsRegex(RuntimeWarning, "reordered by timestamp_ms"):
            source = self.source()
        self.assertEqual([1000, 1100], [time for time, _ in source.groups])

    def test_invalid_later_row_fails_before_any_playback(self):
        self.write([self.row, dict(self.row, timestamp_ms="1100", pos_east_m="bad")])
        with self.assertRaisesRegex(ValueError, "row 3: pos_east_m must be numeric"):
            self.source()

    def test_invalid_field_ranges_and_nonfinite_values_name_the_field(self):
        for field, value in (("timestamp_ms", "-1"), ("timestamp_ms", str(2**53)),
                             ("uav_id", "0"), ("uav_id", str(2**32)), ("uav_id", "1.5"),
                             ("state_age_ms", "-1"), ("mode", "256"), ("conflict", "3"),
                             ("drop", "-2"), ("planner", "  "), ("vel_up_mps", "inf"),
                             ("pos_north_m", "nan"), ("target_up_m", "NaN"),
                             ("tcpa_s", "-0.5"), ("dcpa_m", "-2"),
                             ("min_separation_m", "-3"), ("compute_time_ms", "-0.1")):
            with self.subTest(field=field, value=value):
                self.write([dict(self.row, **{field: value})])
                with self.assertRaisesRegex(ValueError, "row 2: " + field):
                    self.source()

    def test_unknowns_bom_extra_named_columns_and_quoted_values_are_preserved(self):
        row = dict(self.row, planner='custom, "planner"', note="kept as extra column")
        self.write([row])
        with warnings.catch_warnings(record=True) as found:
            source = self.source()
        self.assertFalse(found)
        snapshot = source.make_snapshot(0)
        uav = snapshot["uavs"][0]
        self.assertEqual(row["planner"], uav["monitoring"]["planner"])
        self.assertEqual("STALE", uav["status"])
        self.assertEqual("UNKNOWN", uav["monitoring"]["risk_level"])
        self.assertIsNone(uav["target_position_enu_m"])
        self.assertIsNone(uav["monitoring"]["tcpa_s"])
        self.assertEqual([], snapshot["alerts"])
        self.assertEqual([], snapshot["system_status"])
        self.assertEqual("REPLAY", snapshot["data_mode"])

    def test_duplicate_headers_missing_fields_and_extra_values_fail(self):
        fields = sorted(self.row)
        self.write([self.row], fields=fields + [fields[0]])
        with self.assertRaisesRegex(ValueError, "row 1: duplicate column"):
            self.source()
        self.write([self.row])
        text = Path(self.path).read_text(encoding="utf-8-sig")
        with open(self.path, "w", encoding="utf-8") as f:
            f.write(text.rstrip() + ",extra\n")
        with self.assertRaisesRegex(ValueError, "row 2: extra values"):
            self.source()
        with open(self.path, "w", encoding="utf-8") as f:
            f.write(",".join(fields) + "\n1000\n")
        with self.assertRaisesRegex(ValueError, "row 2: missing value"):
            self.source()

    def test_missing_header_empty_file_and_malformed_quoting_fail(self):
        for text, error in (("", "missing required columns"),
                            (",".join(sorted(self.row)) + "\n", "no data rows"),
                            (",".join(sorted(self.row)) + '\n"unterminated', "malformed CSV")):
            with self.subTest(error=error):
                Path(self.path).write_text(text)
                with self.assertRaisesRegex(ValueError, error):
                    self.source()


if __name__ == "__main__":
    unittest.main()
