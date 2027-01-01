"""End-to-end checks on the installed-model protocol, including broken samples."""
from argparse import Namespace
import json
import os
import signal
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import svc

FIX = Path(__file__).resolve().parents[1] / "fixtures"
KERNEL = Path(os.environ["SVC_TEST_KERNEL"])


def read(path):
    return json.loads(path.read_text())


class RunnerTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.args = Namespace(out=self.root / "out", stations=FIX / "stations.json",
                              mission=FIX / "mission.json", profile="T4-I", cases="A,B")

    def pair(self, ids):
        self.args.cases = ids
        self.args.out = self.root / ids
        svc.run(self.args, KERNEL)
        return read(self.args.out / "comparison.json")

    def test_order_and_self_control(self):
        for ids, delta in [("A,B", 1), ("B,A", -1), ("A,A", 0), ("Half,B", .5)]:
            result = self.pair(ids)
            self.assertAlmostEqual(result["final_right_minus_left"]["temperature_k"], delta)
            self.assertNotEqual(result["runs"]["left"]["run_id"], result["runs"]["right"]["run_id"])
            folder = self.args.out / "left"
            rows = [json.loads(line) for line in (folder / "frames.jsonl").read_text().splitlines()]
            self.assertEqual([r["time_ns"] for r in rows], [k * 100000000 for k in range(101)])
            self.assertIsNone(rows[-1]["interval"])
            self.assertIsNone(rows[0]["state"]["soc"])
            self.assertEqual(rows[0]["reasons"]["state.soc"], "NOT_APPLICABLE")
            mass = read(folder / "mass.json")
            self.assertEqual(mass["applied_inertia_com_body_kg_m2"], mass["inertia_com_body_kg_m2"])
        with self.assertRaises(FileExistsError):
            self.pair("Half,B")

    def test_overload(self):
        self.args.profile = "T4-E"
        self.pair("A,B")
        summary = read(self.args.out / "right/summary.json")
        self.assertEqual(summary["execution_status"], "COMPLETED")
        self.assertEqual(summary["viability"], "FAIL")
        self.assertEqual(summary["hono_viability"], "UNASSESSED")
        self.assertAlmostEqual(summary["final_state"]["unserved_energy_j"], 62510)

    def test_malformed_samples_keep_previous_evidence(self):
        self.args.profile = "T4-E"
        original = svc.record
        for field in ("temperature_k", "thermal_residual_j"):
            def corrupt(row, manifest, k, n):
                if k == 2 and manifest["case_id"] == "A":
                    if field == "temperature_k":
                        del row["state"][field]
                    else:
                        row["interval"][field] = None
                return original(row, manifest, k, n)
            self.args.out = self.root / field
            with patch.object(svc, "record", corrupt), self.assertRaises(ValueError):
                svc.run(self.args, KERNEL)
            left = read(self.args.out / "left/summary.json")
            self.assertEqual(left["last_committed_k"], 1)
            self.assertEqual(left["execution_status"], "ERROR")
            self.assertEqual(left["viability"], "FAIL")
            self.assertEqual(read(self.args.out / "right/summary.json")["execution_status"], "COMPLETED")
            self.assertFalse(read(self.args.out / "comparison.json")["comparable"])

    def test_invalid_case_isolated(self):
        data = read(self.args.stations)
        data["cases"][0]["components"][0]["mass_kg"] = -1
        self.args.stations = self.root / "bad.json"
        self.args.stations.write_text(json.dumps(data))
        with self.assertRaises(ValueError):
            svc.run(self.args, KERNEL)
        self.assertEqual(read(self.args.out / "right/summary.json")["execution_status"], "COMPLETED")

    def test_interrupt_at_frame_commit(self):
        self.args.profile = "T4-E"
        original = Path.open

        def intercept(path, *args, **kwargs):
            stream = original(path, *args, **kwargs)
            if path.name == "frames.jsonl":
                write = stream.write

                def interrupt_after_write(data):
                    size = write(data)
                    os.kill(os.getpid(), signal.SIGINT)
                    return size

                stream.write = interrupt_after_write
            return stream

        with patch.object(Path, "open", intercept), self.assertRaises(KeyboardInterrupt):
            svc.run(self.args, KERNEL)
        folder = self.args.out / "left"
        row = read(folder / "frames.jsonl")
        summary = read(folder / "summary.json")
        self.assertEqual(summary["execution_status"], "CANCELLED")
        self.assertEqual(summary["last_committed_k"], row["k"])
        self.assertEqual(summary["final_state"], row["state"])
        self.assertEqual(summary["viability"], "FAIL")
        self.assertEqual(summary["items"][0]["first_k"], 0)
        self.assertFalse(read(self.args.out / "comparison.json")["comparable"])

    def test_cancel(self):
        with patch.object(svc, "record", side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
            svc.run(self.args, KERNEL)
        self.assertEqual(read(self.args.out / "left/summary.json")["execution_status"], "CANCELLED")
        self.assertEqual(read(self.args.out / "comparison.json")["execution_status"], "CANCELLED")

    def test_reject_unsupported_mission(self):
        mission = read(self.args.mission)
        mission["orbit"]["j2"] = True
        self.args.mission = self.root / "bad.json"
        self.args.mission.write_text(json.dumps(mission))
        with self.assertRaises(ValueError):
            svc.run(self.args, KERNEL)
        self.assertEqual(read(self.args.out / "comparison.json")["execution_status"], "ERROR")
