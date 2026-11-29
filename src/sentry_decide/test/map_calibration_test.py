#!/usr/bin/env python3
import importlib.util
import math
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
TOOL = ROOT / "src/sentry_decide/tools/calibrate_tunnel_transform.py"
spec = importlib.util.spec_from_file_location("calibrate_tunnel_transform", TOOL)
assert spec and spec.loader
cal = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = cal
spec.loader.exec_module(cal)


class MapCalibrationTest(unittest.TestCase):
    def setUp(self):
        self.tunnels_path = ROOT / "src/sentry_decide/config/geometry/tunnels.yaml"
        self.tunnels = cal.load_decision_tunnels(self.tunnels_path)

    def _pairs_for(self, truth):
        rows = []
        for index, (name, decision_xy) in enumerate(self.tunnels.items(), start=1):
            rows.append(
                cal.PointPair(
                    physical_id=f"H{index}",
                    tunnel_name=name,
                    map_xy=truth.inverse().apply(decision_xy),
                    decision_xy=decision_xy,
                )
            )
        return rows

    def test_exact_similarity_round_trip(self):
        truth = cal.Similarity(scale=0.987, rotation_rad=math.radians(3.25), tx=1.2, ty=-2.4)
        pairs = self._pairs_for(truth)
        fit = cal.fit_similarity(pairs, model="similarity")
        self.assertAlmostEqual(fit.scale, truth.scale, places=12)
        self.assertAlmostEqual(fit.rotation_rad, truth.rotation_rad, places=12)
        self.assertAlmostEqual(fit.tx, truth.tx, places=12)
        self.assertAlmostEqual(fit.ty, truth.ty, places=12)
        self.assertLess(max(row["residual_m"] for row in cal.residuals(pairs, fit)), 1e-10)
        point = (4.2, -1.7)
        round_trip = fit.inverse().apply(fit.apply(point))
        self.assertAlmostEqual(point[0], round_trip[0], places=12)
        self.assertAlmostEqual(point[1], round_trip[1], places=12)

    def test_rigid_model_forces_unit_scale(self):
        truth = cal.Similarity(scale=1.0, rotation_rad=math.radians(-7.0), tx=-0.5, ty=3.1)
        pairs = self._pairs_for(truth)
        fit = cal.fit_similarity(pairs, model="rigid")
        self.assertEqual(fit.scale, 1.0)
        self.assertAlmostEqual(fit.rotation_rad, truth.rotation_rad, places=12)
        self.assertAlmostEqual(fit.tx, truth.tx, places=12)
        self.assertAlmostEqual(fit.ty, truth.ty, places=12)

    def test_pair_file_requires_six_unique_physical_ids(self):
        truth = cal.Similarity(scale=1.0, rotation_rad=0.0, tx=0.0, ty=0.0)
        rows = [
            {"physical_id": row.physical_id, "decision_tunnel": row.tunnel_name,
             "map_center": list(row.map_xy)}
            for row in self._pairs_for(truth)
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "pairs.yaml"
            path.write_text(yaml.safe_dump({"schema": cal.PAIRS_SCHEMA, "pairs": rows}), encoding="utf-8")
            self.assertEqual(len(cal.load_pairs(path, self.tunnels)), 6)
            rows[-1]["physical_id"] = rows[0]["physical_id"]
            path.write_text(yaml.safe_dump({"schema": cal.PAIRS_SCHEMA, "pairs": rows}), encoding="utf-8")
            with self.assertRaisesRegex(cal.CalibrationError, "duplicate physical_id"):
                cal.load_pairs(path, self.tunnels)

    def test_cli_threshold_defaults_and_override(self):
        args = cal.parse_args(['--tunnels', str(self.tunnels_path), '--pairs', 'pairs.yaml', '--output', 'out.yaml'])
        self.assertEqual((args.max_point_residual_m, args.max_loo_residual_m), (0.05, 0.10))
        args = cal.parse_args(['--tunnels', str(self.tunnels_path), '--pairs', 'pairs.yaml', '--output', 'out.yaml',
                               '--max-point-residual-m', '0.02', '--max-loo-residual-m', '0.04'])
        self.assertEqual((args.max_point_residual_m, args.max_loo_residual_m), (0.02, 0.04))

    def test_failed_fit_does_not_overwrite_calibration(self):
        rows = [dict(physical_id=p.physical_id, decision_tunnel=p.tunnel_name, map_center=list(p.map_xy))
                for p in self._pairs_for(cal.Similarity(1.0, 0.0, 0.0, 0.0))]
        rows[0]['map_center'][0] += 1.0
        with tempfile.TemporaryDirectory() as directory:
            pairs = Path(directory)/'pairs.yaml'
            output = Path(directory)/'calibration.yaml'
            pairs.write_text(yaml.safe_dump(dict(schema=cal.PAIRS_SCHEMA, pairs=rows)))
            output.write_text('previous calibration')
            self.assertEqual(cal.main(['--pairs', str(pairs), '--tunnels', str(self.tunnels_path),
                                       '--output', str(output)]), 2)
            self.assertEqual(output.read_text(), 'previous calibration')

    def test_full_report_contains_both_matrix_directions_and_loo(self):
        truth = cal.Similarity(scale=1.01, rotation_rad=math.radians(1.0), tx=0.2, ty=0.3)
        pairs = self._pairs_for(truth)
        fit = cal.fit_similarity(pairs, model="similarity")
        report = cal.build_document(
            pairs,
            fit,
            model="similarity",
            max_point_residual_m=1e-9,
            max_loo_residual_m=1e-9,
        )
        self.assertTrue(report["team_independent"])
        self.assertTrue(report["fit"]["approved"])
        self.assertIn("T_decision_from_map", report["transform"])
        self.assertIn("T_map_from_decision", report["transform"])
        self.assertEqual(len(report["leave_one_out"]), 6)


if __name__ == "__main__":
    unittest.main()
