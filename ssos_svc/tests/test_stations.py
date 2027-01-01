"""G0 station interface and independent T1 references."""

from copy import deepcopy
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from stations import _rotation, load_stations, mass_properties, validate_pair

FIXTURE = Path(__file__).resolve().parents[1] / "fixtures" / "stations.json"


class StationTests(unittest.TestCase):
    def setUp(self):
        self.cases = load_stations(FIXTURE)

    def test_reference_tensors_and_contributions(self):
        expected = {
            "A": ([0, 0, 0], [0.5, 18.5, 18.5], 0),
            "B": ([1, 1, 0], [6.5, 6.5, 12.5], 3),
            "Half": ([0, 1/6, 0], [2/3, 18.5, 56/3], 1.5),
        }
        for name, (center, diag, xy) in expected.items():
            with self.subTest(case=name):
                out = mass_properties(self.cases[name])
                self.assertEqual(out["case_id"], name)
                self.assertEqual(out["body_frame_id"], "body")
                self.assertEqual(out["total_mass_kg"], 3)
                terms = out["contributions"]
                self.assertEqual(sum(t["mass_kg"] for t in terms), 3)
                inertia = out["inertia_com_body_kg_m2"]
                for i in range(3):
                    moment = sum(t["first_moment_body_kg_m"][i] for t in terms)
                    self.assertAlmostEqual(moment / 3, center[i])
                    self.assertAlmostEqual(out["com_body_m"][i], center[i], delta=1e-9)
                    for j in range(3):
                        ref = diag[i] if i == j else (xy if i + j == 1 else 0)
                        total = sum(t["intrinsic_body_kg_m2"][i][j]
                                    + t["shift_body_kg_m2"][i][j] for t in terms)
                        self.assertAlmostEqual(total, inertia[i][j], delta=1e-9)
                        self.assertEqual(inertia[i][j], inertia[j][i])
                        self.assertAlmostEqual(inertia[i][j], ref, delta=1e-9 + 1e-8 * abs(ref))

    def test_reordering_and_quaternion_sign(self):
        for case in self.cases.values():
            other = deepcopy(case)
            other["components"].reverse()
            for p in other["components"]:
                p["faces"].reverse()
                p["q_body_from_local_xyzw"] = [0, 0, 0, -1]
            validate_pair(case, other)
            self.assertEqual(mass_properties(case), mass_properties(other))
            validate_pair(self.cases["A"], other)
            validate_pair(other, self.cases["A"])

    def test_active_rotation_and_nonuniform_dimensions(self):
        q = [0, 0, math.sqrt(0.5), math.sqrt(0.5)]
        self.assertAlmostEqual(_rotation(q)[1][0], 1)
        case = self.cases["A"]
        part = next(p for p in case["components"] if p["component_id"] == "moving")
        part.update(q_body_from_local_xyzw=q, size_m=[2, 1, 1], mass_kg=2)
        for face in part["faces"]:
            face["center_local_m"][0] *= 2
            if not face["normal_local"][0]:
                face["area_m2"] *= 2
        out = mass_properties(case)
        self.assertEqual(out["com_body_m"], [-0.75, 0, 0])
        term = next(t for t in out["contributions"] if t["component_id"] == "moving")
        self.assertAlmostEqual(term["intrinsic_body_kg_m2"][0][0], 5/6)
        self.assertAlmostEqual(term["intrinsic_body_kg_m2"][1][1], 1/3)

    def test_undeclared_changes(self):
        for key, value in (("mass_kg", 2), ("center_body_m", [0, 3, 1]),
                           ("q_body_from_local_xyzw", [1, 0, 0, 0])):
            b = deepcopy(self.cases["B"])
            next(p for p in b["components"] if p["component_id"] == "moving")[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate_pair(self.cases["A"], b)

    def test_bad_inputs(self):
        original = json.loads(FIXTURE.read_text(encoding="utf-8"))
        original["cases"].sort(key=lambda c: c["case_id"])
        parts = original["cases"][0]["components"]
        parts.sort(key=lambda p: ["moving", "center", "right"].index(p["component_id"]))
        parts[0]["faces"].sort(key=lambda f: f["face_id"] != "moving.-X")
        with TemporaryDirectory() as directory:
            path = Path(directory) / "input.json"
            path.write_text('{"units":"SI","units":"SI"}', encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "duplicate JSON key"):
                load_stations(path)
            for field, value in [
                ("units", "CGS"), ("schema_version", "2"), ("cases", []),
                ("cases.0.case_id", "B"), ("cases.0.configuration_version", "2"),
                ("component_id", "center"), ("mass_kg", None), ("mass_kg", True),
                ("mass_kg", math.nan), ("mass_kg", -1), ("size_m", [0, 1, 1]),
                ("center_body_m", [1]), ("center_body_m.0", math.inf),
                ("q_body_from_local_xyzw", [1, 1, 1, 1]), ("faces.0.area_m2", 2),
                ("faces.0.face_id", "moving.+X"), ("faces.0.normal_local.1", 1),
                ("faces.0.center_local_m.0", 0), ("faces", []),
                ("cases.0.components.1.center_body_m.0", 1),
            ]:
                data = deepcopy(original)
                obj = data if field.split(".")[0] in data else data["cases"][0]["components"][0]
                keys = [int(k) if k.isdigit() else k for k in field.split(".")]
                for k in keys[:-1]:
                    obj = obj[k]
                if value is None:
                    del obj[keys[-1]]
                else:
                    obj[keys[-1]] = value
                path.write_text(json.dumps(data), encoding="utf-8")
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    load_stations(path)


if __name__ == "__main__":
    unittest.main()
