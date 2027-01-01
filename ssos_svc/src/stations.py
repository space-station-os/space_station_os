"""Static station geometry and body-frame mass properties for Spiral 1."""

import json
import math

_AXES = range(3)
_MOVING = {"A": [-3, 0, 0], "B": [0, 3, 0], "Half": [-3, 0.5, 0]}
_HEADER = {
    "schema_version": "1.0.0",
    "units": "SI",
    "body_frame": {"id": "body", "handedness": "right", "origin_component_id": "center",
                   "axes": "fixed to center local axes"},
    "quaternion_convention": "xyzw active local-to-body",
    "support_model": "massless rigid non-occluding",
    "resource_model": "none",
}


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _unique(pairs):
    result = {}
    for key, value in pairs:
        _require(key not in result, f"duplicate JSON key: {key}")
        result[key] = value
    return result


def _fields(obj, keys, path):
    _require(isinstance(obj, dict), f"{path}: expected object")
    diff = set(keys) ^ obj.keys()
    _require(not diff, f"{path}: missing or unexpected fields {diff}")


def _index(items, key, ids, path):
    _require(isinstance(items, list), f"{path}: expected array")
    result = {}
    for i, item in enumerate(items):
        name = item.get(key) if isinstance(item, dict) else None
        _require(isinstance(name, str) and name in ids, f"{path}[{i}]: invalid {key} {name}")
        _require(name not in result, f"{path}: duplicate {key} {name}")
        result[name] = item
    _require(result.keys() == set(ids), f"{path}: missing {set(ids) - result.keys()}")
    return result


def _number(value, path):
    try:
        valid = type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        valid = False
    _require(valid, f"{path}: expected finite number")


def _vector(values, path, n=3):
    _require(isinstance(values, list) and len(values) == n, f"{path}: expected {n} entries")
    for value in values:
        _number(value, path)
    return values


def _check_faces(part, path):
    size = list(map(float, part["size_m"]))
    ids = {f"{part['component_id']}.{s}{a}" for s in "-+" for a in "XYZ"}
    faces = _index(part["faces"], "face_id", ids, path + ".faces")
    for name, face in faces.items():
        label = f"{path}.{name}"
        _fields(face, ("face_id", "center_local_m", "normal_local", "area_m2"), label)
        i = "XYZ".index(name[-1])
        normal = [0, 0, 0]
        normal[i] = 1 if name[-2] == "+" else -1
        expected = [x * size[i] / 2 for x in normal] + normal
        expected.append(size[(i + 1) % 3] * size[(i + 2) % 3])
        actual = (_vector(face["center_local_m"], label + ".center_local_m")
                  + _vector(face["normal_local"], label + ".normal_local"))
        _number(face["area_m2"], label + ".area_m2")
        actual.append(face["area_m2"])
        _require(face["area_m2"] > 0 and all(
            math.isfinite(y) and abs(x - y) <= 1e-9 + 1e-8 * abs(y)
            for x, y in zip(actual, expected)), f"{label}: inconsistent face geometry")


def _parts(case):
    _fields(case, ("case_id", "configuration_version", "components"), "case")
    cid = case["case_id"]
    _require(isinstance(cid, str) and cid in _MOVING, "invalid case_id")
    _require(case["configuration_version"] == "1.0.0", f"{cid}: unsupported configuration_version")
    parts = _index(case["components"], "component_id", {"moving", "right", "center"}, cid)
    for name, p in parts.items():
        path = f"{cid}.{name}"
        _fields(p, ("component_id", "shape", "size_m", "mass_kg", "center_body_m",
                    "q_body_from_local_xyzw", "faces"), path)
        _require(p["shape"] == "uniform_box", f"{path}: unsupported shape")
        _number(p["mass_kg"], path + ".mass_kg")
        _require(p["mass_kg"] > 0, f"{path}: nonpositive mass_kg")
        size = _vector(p["size_m"], path + ".size_m")
        _require(min(size) > 0, f"{path}: nonpositive size_m")
        r = _vector(p["center_body_m"], path + ".center_body_m")
        q = _vector(p["q_body_from_local_xyzw"], path + ".q_body_from_local_xyzw", 4)
        _require(abs(math.hypot(*q) - 1) <= 1e-9, f"{path}: non-unit quaternion")
        if name == "center":
            _require(not any(r + q[:3]), f"{path}: inconsistent body frame")
        _check_faces(p, path)
    return parts


def load_stations(path, *, defer_cases=False):
    """Read all G0 cases, preserving the source records and rejecting ambiguous input."""
    with open(path, encoding="utf-8") as stream:
        data = json.load(stream, object_pairs_hook=_unique)
    _fields(data, {*_HEADER, "cases"}, "stations")
    for key, value in _HEADER.items():
        _require(data[key] == value, f"stations: unsupported {key}")
    cases = _index(data["cases"], "case_id", _MOVING, "cases")
    if not defer_cases:
        for case in cases.values():
            _parts(case)
    return cases


def validate_pair(a, b):
    """Permit either comparison order, self-comparisons and the Half control."""
    for case in (a, b):
        parts = _parts(case)
        cid = case["case_id"]
        positions = {"moving": _MOVING[cid], "right": [3, 0, 0], "center": [0, 0, 0]}
        for name, p in parts.items():
            _require(p["mass_kg"] == 1 and p["size_m"] == [1, 1, 1]
                     and p["center_body_m"] == positions[name]
                     and not any(p["q_body_from_local_xyzw"][:3]),
                     f"{cid}.{name}: undeclared configuration difference")


def _rotation(q):
    norm = math.hypot(*q)
    x, y, z, w = (v / norm for v in q)
    return [
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ]


def _matrix(entry):
    return [[entry(i, j) for j in _AXES] for i in _AXES]


def _contribution(part, com):
    m, size = part["mass_kg"], part["size_m"]
    pos = part["center_body_m"]
    d = [x - c for x, c in zip(pos, com)]
    rot = _rotation(part["q_body_from_local_xyzw"])
    diag = [m / 12 * sum(size[k]**2 for k in _AXES if k != i) for i in _AXES]

    def shift(i, j):
        if i == j:
            return m * sum(d[k]**2 for k in _AXES if k != i)
        return -m * (d[i] * d[j])

    return {
        "component_id": part["component_id"],
        "mass_kg": m,
        "first_moment_body_kg_m": [m * x for x in pos],
        "intrinsic_body_kg_m2": _matrix(
            lambda i, j: sum(rot[i][k] * rot[j][k] * diag[k] for k in _AXES)),
        "shift_body_kg_m2": _matrix(shift),
    }


def mass_properties(case):
    """Return the full inertia tensor about the composite COM in body axes."""
    indexed = _parts(case)
    parts = [indexed[k] for k in sorted(indexed)]
    try:
        mass = math.fsum(p["mass_kg"] for p in parts)
        com = [math.fsum(p["mass_kg"] * p["center_body_m"][i] for p in parts) / mass
               for i in _AXES]
        terms = [_contribution(p, com) for p in parts]
        inertia = _matrix(lambda i, j: math.fsum(
            t["intrinsic_body_kg_m2"][i][j] + t["shift_body_kg_m2"][i][j] for t in terms))
        # Sylvester's criterion for a symmetric positive definite 3x3 tensor.
        (a, b, c), (_, e, f), (_, _, g) = inertia
        minor = a*e - b*b
        det = minor*g + 2*b*c*f - a*f*f - e*c*c
        _require(a > 0 and minor > 0 and det > 0 and math.isfinite(det),
                 f"{case['case_id']}: invalid inertia tensor")
    except OverflowError as exc:
        raise ValueError(f"{case['case_id']}: mass properties overflow") from exc
    return {
        "case_id": case["case_id"],
        "configuration_version": case["configuration_version"],
        "body_frame_id": "body",
        "total_mass_kg": mass,
        "com_body_m": com,
        "inertia_com_body_kg_m2": inertia,
        "contributions": terms,
    }
