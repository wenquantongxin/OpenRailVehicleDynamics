"""Hand-computable checks for the VTT control app."""

import csv
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, sys.argv.pop(1))
from vtt_control import effective_parameters, replay
from vtt_metrics import read_observations, summarize


TASK = {
    "road_meters": {"min_x": -2, "max_x": 20, "min_y": -4, "max_y": 4},
    "circle_meters": {"x": 2, "y": 1, "radius": 0.25},
    "rectangle_meters": {"x": 3, "y": 2, "length": 1, "width": 0.5},
    "body_length_meters": 1, "body_width_meters": 0.5, "target_speed_meters_per_second": 6,
}


class VttControlTest(unittest.TestCase):
    def test_clearances_between_frames(self):
        cars = [[(0, 1, 0), (5, 1, 0)], [(8, -1, 0)] * 2, [(10, -3.5, 0)] * 2]
        hinges = [[(0, 0)] * 2] * 2
        summary = summarize([0, 0.005], cars, hinges, TASK)["geometry"]
        circle = summary["circle"]
        self.assertEqual((circle["clearance_m"], circle["car"], circle["time_s"]), (-0.25, 1, 0.002))
        self.assertEqual(circle["continuous_lower_bound_m"], -0.5)
        self.assertEqual(summary["rectangle"]["clearance_m"], 0.5)
        self.assertEqual(summary["rectangle"]["continuous_lower_bound_m"], 0)
        self.assertEqual((summary["road"]["clearance_m"], summary["road"]["car"]), (0.25, 3))
        self.assertEqual(summary["all_cleared_at_s"], 0.005)

        # The two narrow rectangles cross through their centres, with all corners outside.
        cars[0] = [(3, 2, math.pi / 2)] * 2
        crossed = summarize([0, 0.005], cars, hinges, TASK | {"body_length_meters": 4})["geometry"]
        self.assertEqual(crossed["rectangle"]["clearance_m"], 0)
        self.assertIsNone(crossed["all_cleared_at_s"])

    def test_parameters_projection_and_replay(self):
        parameters = {"prediction": {"hinge_force_weight": 1e-4, "horizon": 30}}
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            controller = directory / "ea_mpc.json"
            controller.write_text(json.dumps(parameters))
            self.assertEqual(effective_parameters(controller, None), parameters)
            self.assertEqual(effective_parameters(controller, 0), {"prediction": {"hinge_force_weight": 0, "horizon": 30}})
            self.assertEqual(json.loads(controller.read_text()), parameters)

            with (directory / "observations.csv").open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(["time_s"] + [f"car{i}_{key}" for i in (1, 2, 3)
                                               for key in ("x_m", "y_m", "heading_rad")]
                                + [f"joint{joint}_world_f{key}_N" for joint in ("12", "23") for key in "xy"])
                for time, force in [(0, 0), (0.005, -5), (0.015, -5)]:
                    writer.writerow([time, 2, 1, 0.3, 6, 4, 0, 6, 2, 0, 0, force, 0, 4])
            times, cars, hinges = read_observations(directory / "observations.csv")
            self.assertEqual(cars[0][0], (2, -1, -0.3))
            self.assertEqual(hinges[0], [(0, 0), (3, 4), (3, 4)])
            self.assertEqual(hinges[1], [(4, 0)] * 3)
            (directory / "task.json").write_text(json.dumps(TASK))
            replay(directory)
            hinge = json.loads((directory / "summary.json").read_text())["hinge"]
            # Over the two unequal intervals the trapezoidal weights of the nonzero samples sum to 5/6.
            self.assertEqual(hinge["12"]["planar_peak_N"], 5)
            self.assertEqual(hinge["12"]["peak_time_s"], 0.005)
            self.assertAlmostEqual(hinge["12"]["component_rms_N"], math.sqrt(25 * 5 / 12))
            self.assertAlmostEqual(hinge["12"]["longitudinal_rms_N"], 3 * math.sqrt(5 / 6))
            self.assertAlmostEqual(hinge["both"]["aggregate_rms_N"], math.sqrt((25 * 5 / 6 + 16) / 4))

            page = (directory / "replay.html").read_text(encoding="utf-8")
            record = json.loads(page.split('<script id="record" type="application/json">')[1].split("</script>")[0])
            self.assertEqual(record["times"], times)
            self.assertEqual(record["cars"][0][-1], [2, -1, -0.3])
            self.assertEqual(record["hinges"][0][-1], [3, 4])
            self.assertEqual(record["hinge_weight"], 1e-4)


if __name__ == "__main__":
    unittest.main()
