# Station Viability Check • Spiral 1

This optional package runs matched pairs of **synthetic reference configurations**.
Three rigid unit cubes share one receiver (`center.-X`). Only the position of
`moving` changes. No station launch or default SSOS configuration is modified.

## Build and test

From the repository root, with CMake 3.20+, a C++17 compiler and Python 3.10+:

```sh
cmake -S ssos_svc -B build/svc -DSVC_STANDALONE=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/svc --parallel 4
ctest --test-dir build/svc --output-on-failure
cmake --install build/svc --prefix "$PWD/install/svc"
```

The standalone build compiles the existing sibling `ssos_eps` physics sources.
With a sourced ROS 2 workspace the default ament build uses the installed
`ssos_eps` export. Run `colcon build --packages-up-to ssos_svc`, source the
workspace, then use `colcon test --packages-select ssos_svc` and
`colcon test-result --verbose`. Use `ros2 run ssos_svc svc` in place of
the executable below for this build.

## Run a comparison

```sh
install/svc/lib/ssos_svc/svc run \
  --stations ssos_svc/fixtures/stations.json \
  --mission ssos_svc/fixtures/mission.json \
  --profile T6 --cases A,B --out results-t6
```

Use a **new output directory** each time. The runner saves the exact inputs
and case manifests locally. Keep result folders out of version control.
Open `ssos_svc/src/replay.html` in a browser with directory selection support
and choose the output directory. The installed copy is in
`share/ssos_svc/replay.html`. Compare the same step on both sides. At the
last step only state values exist. Playback speed does not affect integration.
The viewer reads both files into memory. Allow several hundred MB for T6.

| Profile | Cases | Duration | Purpose |
|---|---|---|---|
| T4-I | A, Half, B | 10 s | Fixed attitude. Ideal extraction, 0/100/200 W and 0/0.5/1 K rise |
| T4-E | A, Half, B | 10 s | EPS overload. A registered 6251 W load is shed, leaving 62510 J unserved |
| T6 | A, B | 5828.6 s | One circular orbit, a 0.1 s body torque pulse, 100 W demand and a fixed thermal bath |

Select exactly two cases. Reversing them reverses signed differences.
A,A is a repeatability control. G1 accepts only the bundled versioned profiles
and geometries. The runner pins the normalized mission to the constants in the
models to prevent silent parameter overrides. The JSON schemas describe record
structure. Additional semantic checks apply to the reference cases.

## Reading the evidence

The Python adapter calculates COM and the full inertia tensor, then checks
the applied C++ tensor. Each run starts a fresh process. The C++ kernel
propagates body-to-inertial quaternions (xyzw), evaluates cylindrical eclipse
and the projected shadow on the receiver, drives EPS and subtracts extracted
power from absorbed solar heat. Frames carry the left state and the following
0.1 s interval. The final state has a null interval. Energy residuals use the
panel and electrical terminal boundaries. Battery storage includes internal
effects. All heat from downstream loads is outside the receiver boundary.

- `comparison.json` reports completion and final right-minus-left values.
- Each side has `manifest.json`, `mass.json`, `frames.jsonl` and `summary.json`
  on success. An invalid run can have only partial evidence.
- A zero exit code indicates a completed comparison. T4-E should complete
  with a synthetic mandatory-service FAIL. Interrupted or invalid comparisons
  return nonzero. No profile establishes Hono viability.

The standalone models exclude J2, drag, closed-loop control, actuator
limits, moving surfaces, coolant feedback and detailed radiation. The
receiver color indicates face-average irradiance. There is no inferred
sub-face temperature distribution. These cases do not qualify long-term operation or
replace ROS integration and regression tests.

## G2.1 comparison views

The source viewer loads the local scripts under `src/view`. CMake bundles them
into one offline `share/ssos_svc/replay.html` at build time. Open the viewer
and select the entire result directory. The physics runner is unchanged.
The repository does not include recorded runs.

- **Configuration** shows the moving module, the previous location in the
  right pane and the body-frame displacement. The line is a design change.
- **Mass properties** compares centers of mass, principal axes and rings
  with radii of gyration. Equal principal moments have nonunique axes.
- **GNC** shows angular rate, angular momentum and the initial torque and
  acceleration directions. The dashed inertial trail tracks the right cube.
- **Illumination** reconstructs the shadow polygon on the receiver using
  G0 unit-box geometry and validates its area against each front-facing
  visibility record. The rays are illustrative. Eclipse is independent of
  structural visibility. The Sun arrow points toward the Sun.
- **Thermal** uses one 293.15–353.15 K scale and uniform panel temperature.
- **EPS** shows demand, service, battery direction and shedding. Widths
  share a 0–200 W scale. T4-E is an intentional overload.

Both panels use one camera and time index. LVLH axes are along-track,
negative orbit normal and nadir. Drag to orbit, Shift-drag to pan and
scroll to zoom. Click the plot to seek. The summary uses full-run PV
energy and terminal values. Expand it for mass, inertia and energy details.
Temperature limits and Hono viability remain undefined for these cases.

To create a portable HTML file, supply one or more completed local runs.
The first one opens by default. Only package data you are authorized to share.
The exported file contains geometry, manifests, summaries and frame records.

```sh
python3 ssos_svc/tools/pack_replay.py comparison.html results-t6
```

Node.js 18+ enables the optional CTest viewer tests. With Playwright and
Chromium installed, check the embedded T6 A,B comparison with
`python3 ssos_svc/tools/check_replay.py comparison.html`. To test directory
selection, pass the installed viewer path and `--folder results-t6`.
