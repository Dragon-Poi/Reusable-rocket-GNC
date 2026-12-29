import json
import tempfile
import unittest
from pathlib import Path

from landing.replay import build_report, plan_view_radii, presentation_data


class ReplayPresentationTests(unittest.TestCase):
    def test_only_landing_uses_speed_targets_and_position_outer_loop_caps(self):
        samples = [
            {"phase": phase, "target_east_m": "12", "target_north_m": "16",
             "target_leg_height_m": height, "plan_target_vertical_speed_mps": "0"}
            for phase, height in [("correction_burn", "12000"), ("landing_burn", "80"),
                                  ("landing_burn", "20"), ("landing_burn", "2"),
                                  ("landing_burn", "")]
        ]
        samples[1]["plan_status"] = "align_above_target"
        data = presentation_data(samples, [108.54000003, 191, 192, 193, 194])
        self.assertEqual(data["time"][0], 108.54)
        self.assertEqual(data["horizontalTarget"], [None, 5, 3, 1, None])

    def test_camera_zoom_keeps_overshoot_in_view_without_pumping(self):
        distances = [27, 21, 12, 4, 0.1, 2, None, 0.2, 0.1]
        radii = plan_view_radii([0, 1, 3, 5, 6, 6.1, 7, 8, 30], distances)
        self.assertTrue(all(a >= b for a, b in zip(radii, radii[1:])))
        self.assertTrue(all(r >= (d or 0) for r, d in zip(radii, distances)))
        self.assertLess(radii[4] - radii[5], 1)
        self.assertAlmostEqual(radii[-1], 1.25, places=4)
        self.assertEqual(plan_view_radii([0], [None]), [1.25])

    def test_alignment_is_a_substage_and_leg_commands_are_held(self):
        samples = [
            {"phase": "landing_burn", "legs_command": "False", "body_position_x_m": "601000",
             "body_position_y_m": "0", "body_position_z_m": "0"},
            {"phase": "landing_burn", "plan_status": "align_above_target",
             "body_position_x_m": "600500", "body_position_y_m": "0", "body_position_z_m": "0",
             "target_up_speed_mps": "-3", "vertical_speed_mps": "-4"},
            {"phase": "landing_burn", "legs_command": "True", "plan_predicted_impact_s": "inf"},
            {"phase": "touchdown_shutdown", "vertical_speed_mps": "-0.7"},
        ]
        data = presentation_data(samples, [0, 0.0200000001, 0.12, 0.21])
        self.assertEqual(data["time"], [0, 0.02, 0.12, 0.21])
        self.assertEqual(data["phase"], ["landing_burn", "alignment", "final_descent", "touchdown_shutdown"])
        self.assertEqual(samples[2]["phase"], "landing_burn")
        self.assertEqual(data["legs"], [False, False, True, True])
        self.assertEqual(data["alt"], [0, -500, None, None])
        self.assertEqual(data["up"], [None, -3, None, -0.7])
        self.assertIsNone(data["impact"][2])

    def test_alignment_exits_keep_final_descent_without_inventing_a_second_ignition(self):
        for reason in ("complete", "reserve", "timeout"):
            with self.subTest(reason=reason):
                samples = [
                    {"phase": "landing_burn", "phase_reason": f"landing_alignment_{reason}"},
                    {"phase": "landing_burn", "plan_status": "landing_burn",
                     "control_velocity_error_mps": "-0.06", "target_leg_height_m": "1",
                     "target_east_m": "0.4", "target_north_m": "0"},
                ]
                data = presentation_data(samples, [0, 0.1])
                self.assertEqual(data["phase"], ["final_descent", "final_descent"])
                self.assertEqual(data["horizontalTarget"], [None, 0.1])
                self.assertEqual(data["verticalError"], [None, -0.06])
        no_alignment = [{"phase": "landing_burn", "target_leg_height_m": "1"}]
        self.assertEqual(presentation_data(no_alignment, [1])["phase"], ["landing_burn"])

    def test_correction_formula_uses_requested_force_not_throttle_or_measurement(self):
        demand = {"phase": "correction_burn", "control_vertical_thrust_n": "12000",
                  "control_east_thrust_n": "-3000", "control_north_thrust_n": "4000",
                  "actual_thrust_n": "500", "actuator_throttle": "0.55"}
        samples = [demand, dict(demand, control_east_thrust_n=""),
                   dict(demand, phase="ballistic_descent")]
        data = presentation_data(samples, [0, 1, 2])
        self.assertEqual(data["correctionForce"], [13000, None, None])

    def test_standalone_views_and_escaped_data_for_old_logs(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "old.csv"
            dest = source.with_suffix(".html")
            source.write_text("event,ut_s,height_m,error\ncontrol,5,10,\nerror,6,,stopped\n", encoding="utf-8")
            target = "试验</script><script>unexpected()</script>"
            build_report(source, dest, target_name=target, analysis=True, landing_radius_m=2)
            html = dest.read_text(encoding="utf-8")
            self.assertNotIn(target, html)
            self.assertIn('id="trajectory"', html)
            self.assertIn('id="broadcast"', html)
            self.assertIn('id="csv-files" type="file" accept=".csv,text/csv" multiple', html)
            self.assertIn('id="takes"', html)
            self.assertIn('function parseFlightCSV(', html)
            self.assertIn('id="export-video" disabled', html)
            self.assertIn('function exportReplayVideo(', html)
            self.assertIn('var Mediabunny=', html)
            self.assertNotIn('<script src=', html)
            payload = html.split('<script id="flight" type="application/json">')[1].split('</script>')[0]
            data = json.loads(payload)
            self.assertEqual(data["time"], [0])
            self.assertEqual(data["height"], [10])
            self.assertEqual(data["predEast"], [None])
            self.assertEqual(data["target"], target)
            self.assertEqual(data["radius"], 2)
            self.assertTrue(data["interrupted"] and data["analysis"])

    def test_rejects_reversed_times_and_asset_overwrite(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "unordered.csv"
            source.write_text("event,ut_s,height_m\ncontrol,2,1\ncontrol,1,2\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "倒退"):
                build_report(source, source.with_suffix(".html"))
            other = Path(tmp) / "take02.csv"
            other.write_bytes(b"saved flight")
            with self.assertRaisesRegex(ValueError, "CSV"):
                build_report(source, other)
            self.assertEqual(other.read_bytes(), b"saved flight")
            for name in ("replay.css", "replay.js", "replay.html", "replay_csv.js", "replay_export.js",
                         "vendor/mediabunny.min.js", "vendor/mediabunny.LICENSE"):
                with self.assertRaisesRegex(ValueError, "模板"):
                    build_report(source, Path(__file__).resolve().parents[1] / "landing" / name)
