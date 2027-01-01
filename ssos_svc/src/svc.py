#!/usr/bin/env python3
"""Station Viability Check: run and record the three G0 reference profiles."""

import argparse
import hashlib
import json
from pathlib import Path
import platform
import shutil
import signal
import subprocess
import sys
import uuid

from stations import load_stations, mass_properties, validate_pair, _unique, _number, _vector

# Numerical constants live in the C++ models. Reject a different mission rather
# than silently running an edited profile with the original parameters.
MISSION_SHA256 = "fa59f2a20e0af3a6e203b27ce0d7bfcd4dbb2684a4ef9f29d043cde53fb4008d"
IDEAL_UNUSED = {
    "state": ("soc", "stored_energy_j"),
    "interval": ("bus_available_w", "battery_charge_w", "battery_discharge_w",
                 "ssu_loss_w", "bcdu_loss_w", "ddcu_loss_w", "shunted_w"),
}


def encode(data):
    return json.dumps(data, allow_nan=False, separators=(",", ":")) + "\n"


def write(path, data):
    temp = path.with_suffix(".tmp")
    temp.write_text(encode(data), encoding="utf-8")
    temp.replace(path)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_mission(path):
    data = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=_unique)
    canonical = json.dumps(data, sort_keys=True, allow_nan=False).encode()
    if hashlib.sha256(canonical).hexdigest() != MISSION_SHA256:
        raise ValueError("Unsupported mission. G1 only accepts the G0 reference settings.")
    return data


STATE = "temperature_k soc stored_energy_j unserved_energy_j".split()
FLOWS = """visible_fraction irradiance_w_m2 pv_potential_w pv_extracted_w bus_available_w
demand_w served_w unserved_w battery_charge_w battery_discharge_w ssu_loss_w bcdu_loss_w
ddcu_loss_w shunted_w absorbed_w heat_input_w heat_rejected_w electrical_residual_j
thermal_residual_j""".split()
RESIDUALS = ("electrical_residual_j", "thermal_residual_j")
ERRORS = (ValueError, KeyError, TypeError, OverflowError, OSError)
INTERRUPT_OR_ERROR = (KeyboardInterrupt,) + ERRORS


def validate_sample(row, k, n):
    if not isinstance(row, dict) or set(row) != {"k", "state", "interval"}:
        raise ValueError("Invalid kernel record")
    if type(row["k"]) is not int or row["k"] != k or k > n or (row["interval"] is None) != (k == n):
        raise ValueError(f"Invalid or missing interval at step {k}")
    state = row["state"]
    if not isinstance(state, dict):
        raise ValueError("Missing state")
    for key in STATE:
        _number(state[key], key)
    for key in ("omega_body_rad_s", "r_eci_m", "v_eci_m_s"):
        _vector(state[key], key)
    _vector(state["q_eci_from_body_xyzw"], "quaternion", 4)
    if not 0 <= state["soc"] <= 1:
        raise ValueError("Invalid SOC")
    i = row["interval"]
    if i is None:
        return
    for key in FLOWS:
        _number(i[key], key)
    _vector(i["sun_body"], "sun_body")
    if type(i["shed"]) is not bool or type(i["earth_eclipse"]) is not bool:
        raise ValueError("Invalid flags")
    if not 0 <= i["visible_fraction"] <= 1 or not 0 <= i["irradiance_w_m2"] <= 1000:
        raise ValueError("Invalid illumination")
    if any(abs(i[key]) > 1e-6 for key in RESIDUALS):
        raise ValueError("Energy residual exceeds 1e-6 J")


def record(row, manifest, k, n):
    validate_sample(row, k, n)
    row.update(schema_version="1.0.0", quality="VALID", reasons={}, time_ns=k * 100000000)
    for key in ("run_id", "case_id", "profile_id"):
        row[key] = manifest[key]
    ideal = row["profile_id"] == "T4-I"
    i = row["interval"]
    if i is not None:
        i.update(face_id="center.-X", node_id="center.panel",
                 eps_model="ideal_sink" if ideal else "ssos_eps",
                 load_id="ideal_sink" if ideal else "svc_critical")
        if abs(i["demand_w"] - i["served_w"] - i["unserved_w"]) > 1e-6:
            raise ValueError(f"Invalid demand accounting at step {k}")
    if ideal:
        for group, keys in IDEAL_UNUSED.items():
            if row[group] is not None:
                for key in keys:
                    row[group][key] = None
                    row["reasons"][group + "." + key] = "NOT_APPLICABLE"
    return encode(row)


def simulate(folder, kernel, case, mission, manifest, result):
    mass = mass_properties(case)
    tensor = mass["inertia_com_body_kg_m2"]
    moving = next(p for p in case["components"] if p["component_id"] == "moving")
    inputs = [x for line in tensor for x in line] + moving["center_body_m"]
    profile = manifest["profile_id"]
    n = mission["profiles"][profile]["N"]
    with (folder / "frames.jsonl").open("x", encoding="utf-8") as frames, \
            subprocess.Popen([kernel, profile], stdin=subprocess.PIPE,
                             stdout=subprocess.PIPE, text=True) as child:
        try:
            child.stdin.write(" ".join(map(str, inputs)) + "\n")
            child.stdin.close()
            applied = json.loads(child.stdout.readline())
            if applied != tensor:
                raise ValueError("Inertia readback mismatch")
            mass["applied_inertia_com_body_kg_m2"] = applied
            write(folder / "mass.json", mass)
            for k, line in enumerate(child.stdout):
                row = json.loads(line, object_pairs_hook=_unique)
                encoded = record(row, manifest, k, n)
                # The single-threaded POSIX CLI must commit each frame and its
                # verdict together before delivering a pending Ctrl-C.
                mask = signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGINT})
                try:
                    frames.write(encoded)
                    result["last_committed_k"] = k
                    result["final_state"] = row["state"]
                    i = row["interval"]
                    if i is not None:
                        for key in RESIDUALS:
                            result["absolute_sum"][key] += abs(i[key])
                        if i["unserved_w"] > 1e-6 and not result["items"]:
                            result["items"].append(dict(id="mandatory_service", verdict="FAIL",
                                    first_k=k, measured_w=i["unserved_w"], upper_limit_w=1e-6))
                finally:
                    signal.pthread_sigmask(signal.SIG_SETMASK, mask)
            if any(x > 1e-3 for x in result["absolute_sum"].values()):
                raise ValueError("Cumulative absolute energy residual exceeds 1e-3 J")
            if child.wait() or result["last_committed_k"] != n:
                raise ValueError("Kernel did not complete the requested intervals")
        finally:
            if child.poll() is None:
                child.kill()


def run_case(folder, kernel, case, mission, profile, hashes):
    folder.mkdir()
    manifest = dict(run_id=uuid.uuid4().hex, case_id=case["case_id"], profile_id=profile,
                    configuration_version=case.get("configuration_version"), schema_version="1.0.0",
                    baseline=mission["baseline"], sha256=hashes, time=mission["time"],
                    settings=mission["profiles"][profile], units="SI",
                    implementation="ssos_svc 0.1.0", python=platform.python_version(),
                    platform=platform.system(), tolerance_j=dict(interval=1e-6, cumulative=1e-3),
                    assumptions=["rigid unit cubes", "circular orbit", "single thermal node"],
                    scope="Synthetic G0 reference case, center.-X only")
    write(folder / "manifest.json", manifest)
    result = dict(execution_status="RUNNING", last_committed_k=-1, viability="UNASSESSED",
                  diagnostics=[], items=[], absolute_sum=dict(thermal_residual_j=0.,
                                                              electrical_residual_j=0.))
    summary = folder / "summary.json"
    write(summary, result)
    try:
        validate_pair(case, case)
        simulate(folder, kernel, case, mission, manifest, result)
        result["execution_status"] = "COMPLETED"
    except INTERRUPT_OR_ERROR as error:
        result["execution_status"] = "CANCELLED" if isinstance(error, KeyboardInterrupt) else "ERROR"
        result["diagnostics"].append(str(error) or "Interrupted")
        result["next_expected_k"] = result["last_committed_k"] + 1
        if isinstance(error, KeyboardInterrupt):
            raise
    finally:
        result["hono_viability"] = "UNASSESSED"
        if result["items"]:
            result["viability"] = "FAIL"
        else:
            result["diagnostics"].append("No complete set of mandatory viability criteria")
        write(summary, result)
    return manifest["run_id"], result


def run(args, kernel):
    ids = args.cases.split(",")
    args.out.mkdir(parents=True, exist_ok=False)
    path = args.out / "comparison.json"
    comparison = dict(case_ids=ids, profile_id=args.profile, comparable=False, runs={},
                      variable="moving.center_body_m", hono_viability="UNASSESSED",
                      execution_status="RUNNING")
    write(path, comparison)
    try:
        # Validate and run the exact bytes kept for independent replay.
        for file, name in [(args.stations, "stations.json"), (args.mission, "mission.json")]:
            shutil.copyfile(file, args.out / name)
        mission = read_mission(args.out / "mission.json")
        if len(ids) != 2 or not set(ids) <= set(mission["profiles"][args.profile]["case_ids"]):
            raise ValueError("Select two supported case IDs for this profile")
        stations = load_stations(args.out / "stations.json", defer_cases=True)
        pair = [stations[c] for c in ids]
        hashes = {name: digest(args.out / name) for name in ("stations.json", "mission.json")}
        hashes.update(kernel=digest(kernel), runner=digest(Path(__file__)),
                      adapter=digest(Path(__file__).with_name("stations.py")))
        results = []
        for side, case in zip(("left", "right"), pair):
            run_id, result = run_case(args.out / side, kernel, case, mission, args.profile, hashes)
            comparison["runs"][side] = dict(run_id=run_id, status=result["execution_status"])
            results.append(result)
        if any(r["execution_status"] != "COMPLETED" for r in results):
            raise ValueError("Incomplete pair. See per-case summaries.")
        validate_pair(*pair)
        write(args.out / "cases.json", pair)
        delta = {}
        for key in STATE:
            a, b = [r["final_state"][key] for r in results]
            delta[key] = None if a is None or b is None else b - a
        comparison.update(comparable=True, final_right_minus_left=delta,
                          reasons={k: "NOT_APPLICABLE" for k,v in delta.items() if v is None},
                          execution_status="COMPLETED")
    except INTERRUPT_OR_ERROR as error:
        comparison.update(execution_status="CANCELLED" if isinstance(error, KeyboardInterrupt)
                          else "ERROR", diagnostic=str(error) or "Interrupted")
        raise
    finally:
        write(path, comparison)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["run"])
    parser.add_argument("--stations", type=Path, required=True)
    parser.add_argument("--mission", type=Path, required=True)
    parser.add_argument("--profile", choices=["T4-I", "T4-E", "T6"], required=True)
    parser.add_argument("--cases", default="A,B")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    try:
        run(args, Path(__file__).with_name("svc_kernel"))
    except KeyboardInterrupt:
        return 130
    except ERRORS as error:
        print(f"svc: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
