#!/usr/bin/env python3
"""Independent error calculation and reproduction checks for the delay sweep."""

import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from urllib.parse import parse_qs, urlsplit
from xml.etree import ElementTree

import delay_sweep as sweep


HERE = Path(__file__).resolve().parent


def reference_rmse(delay_ms):
    """Propagate yaw errors directly in degrees, without wheel distances."""
    delay_samples = delay_ms // 10
    true_angles = []
    drift = []
    errors = {"aligned_fusion": [], "stale_fusion": [], "gyro_only": []}
    aligned = stale = gyro = 0.0
    for sample in range(1201):
        t = sample / 100
        true_angles.append(60 * min(3, max(0, t - 2)) - 45 * min(3, max(0, t - 7)))
        if sample:
            delta = (0.8 + 0.1 * math.sin(math.tau * 0.9 * t)) / 100
            gyro += delta
            aligned += delta
            stale += delta
        drift.append(gyro)
        captured = sample - delay_samples
        if captured >= 0 and captured % 5 == 0:
            when = captured / 100
            noise = (0.6 * math.sin(math.tau * 1.3 * when)
                     + 0.25 * math.sin(math.tau * 0.7 * when))
            # Correct alignment leaves only the gyro drift since capture.
            # A stale reading misses the actual rotation during transit.
            aligned = 0.85 * aligned + 0.15 * (noise + gyro - drift[captured])
            stale = 0.85 * stale + 0.15 * (noise + true_angles[captured] - true_angles[sample])
        errors["aligned_fusion"].append(aligned)
        errors["stale_fusion"].append(stale)
        errors["gyro_only"].append(gyro)
    return {f"{name}_rmse_deg": math.hypot(*series) / math.sqrt(len(series))
            for name, series in errors.items()}


class DelaySweepChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = sweep.run_sweep()

    def test_grid_profiles_and_visualizer_links(self):
        self.assertEqual([r["encoder_delay_ms"] for r in self.rows], list(range(0, 301, 10)))
        for row in self.rows:
            self.assertEqual([row[k] for k in ("imu_hz", "encoders_hz", "duration_s",
                                                "gyro_bias_deg_s", "gain_per_update")],
                             [100, 20, 12, 0.8, 0.15])
            self.assertEqual(row["author"], "Thomas Thelliez")
            url = urlsplit(row["scenario_url"])
            self.assertEqual(url._replace(fragment="").geturl(),
                             "https://thomasthelliez.com/blog/resources/sensor-fusion-visualizer/")
            self.assertEqual(parse_qs(url.fragment), {"v": ["1"], "bias": ["0.8"], "gain": ["0.15"],
                                                      "delay": [str(row["encoder_delay_ms"])]})

    def test_all_93_scores_against_independent_error_model(self):
        for row in self.rows:
            delay = row["encoder_delay_ms"]
            for field, expected in reference_rmse(delay).items():
                with self.subTest(delay_ms=delay, field=field):
                    self.assertAlmostEqual(row[field], expected, delta=1e-10)

    def test_zero_delay_and_fixed_gyro_baseline(self):
        first = self.rows[0]
        self.assertEqual(first["aligned_fusion_rmse_deg"], first["stale_fusion_rmse_deg"])
        self.assertEqual(len({r["gyro_only_rmse_deg"] for r in self.rows}), 1)

    def test_observed_crossover_and_reference_run(self):
        by_ms = {r["encoder_delay_ms"]: r for r in self.rows}
        gyro = by_ms[0]["gyro_only_rmse_deg"]
        self.assertLess(by_ms[150]["stale_fusion_rmse_deg"], gyro)
        self.assertGreater(by_ms[160]["stale_fusion_rmse_deg"], gyro)
        for series, rmse in [("aligned_fusion", 0.444), ("stale_fusion", 7.071),
                             ("gyro_only", 5.559)]:
            self.assertAlmostEqual(by_ms[200][series + "_rmse_deg"], rmse, delta=0.0005)

    def test_svg_matches_each_run_and_highlights_200_ms(self):
        chart = ElementTree.fromstring(sweep.draw_chart(self.rows))
        self.assertEqual(chart.attrib["role"], "img")
        self.assertIn("Thomas Thelliez", chart.find("{*}desc").text)
        lines = chart.findall(".//{*}polyline")
        dots = chart.findall(".//{*}circle")
        self.assertEqual((len(lines), len(dots)), (3, 3))
        for label, line, dot in zip(("stale_fusion", "gyro_only", "aligned_fusion"), lines, dots):
            points = line.attrib["points"].split()
            self.assertEqual(len(points), 31)
            for pair, row in zip(points, self.rows):
                x, y = map(float, pair.split(","))
                self.assertEqual((x - 72) / 2, row["encoder_delay_ms"])
                self.assertAlmostEqual((446 - y) / 28, row[label + "_rmse_deg"], delta=0.0005 / 28)
            self.assertEqual(dot.attrib["cx"] + "," + dot.attrib["cy"], points[20])

    def test_cli_reproduces_both_published_files(self):
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work) / "new output"
            subprocess.run([sys.executable, "-B", str(HERE / "delay_sweep.py"),
                            "--output-dir", str(folder)], check=True, cwd=work, capture_output=True)
            self.assertEqual(sorted(p.name for p in folder.iterdir()),
                             ["delay-comparison.csv", "delay-comparison.svg"])
            for name in ("delay-comparison.csv", "delay-comparison.svg"):
                self.assertEqual((folder / name).read_bytes(), (HERE / name).read_bytes())
            with (folder / "delay-comparison.csv").open(encoding="utf-8", newline="") as stream:
                exported = list(csv.DictReader(stream))
            self.assertEqual(len(exported), 31)
            for row, record in zip(self.rows, exported):
                for key, value in row.items():
                    if key.endswith("_rmse_deg"):
                        self.assertAlmostEqual(float(record[key]), value, delta=5e-10)
                    else:
                        self.assertEqual(record[key], str(value))


if __name__ == "__main__":
    unittest.main(verbosity=2)
