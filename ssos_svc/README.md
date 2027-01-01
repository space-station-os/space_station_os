# Station Viability Check • Spiral 1

This optional package runs matched pairs of **synthetic reference configurations**.
Three rigid unit cubes share one receiver (`center.-X`). Only the position of
`moving` changes. No station launch or default SSOS configuration is modified.

## What changes when a module moves?

Each cube has a mass of 1 kg and an edge length of 1 m. In A, the moving
cube at (−3, 0, 0) m blocks the central receiver. In B, it moves to
(0, 3, 0) m. Total mass stays at 3 kg, but the center of mass moves from
the origin to (1, 1, 0) m. Both cases receive the same initial torque.

Start with **T6**. In Configuration, locate the moved cube. In GNC, look
for the cross-axis response in B. In Illumination, compare the receiver
before and during Earth eclipse. Then switch to Thermal and EPS at the
same time index. The end-of-run values should be approximately:

| Quantity | A | B |
|---|---:|---:|
| Receiver PV energy | 0 Wh | 105.93 Wh |
| Final receiver temperature | 293.15 K | 307.71 K |
| Final battery state of charge | 78.34% | 79.03% |

Both batteries start at 80%. B harvests more energy and ends with a warmer
receiver. Both batteries lose charge during this orbit. These results support
a layout comparison only. Sustained operation and control authority remain
unassessed.

## Build and test

From the repository root, with CMake 3.20+, a C++17 compiler and Python 3.10+:

```sh
cmake -S ssos_svc -B build/svc -DSVC_STANDALONE=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/svc --parallel 4
ctest --test-dir build/svc --output-on-failure
cmake --install build/svc --prefix "$PWD/install/svc"
```

The standalone build compiles the existing sibling `ssos_eps` physics sources.
The runner uses POSIX signal masking on Linux. Node.js 18+ is optional for
the five JavaScript tests.

### ROS 2 Jazzy alternative

From the workspace containing this repository under `src/`, run:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to ssos_svc --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select ssos_svc --return-code-on-test-failure
colcon test-result --verbose
ctest --test-dir build/ssos_svc --output-on-failure --no-tests=error
share="$(ros2 pkg prefix --share ssos_svc)"
ros2 run ssos_svc svc run --stations "$share/fixtures/stations.json" \
  --mission "$share/fixtures/mission.json" --profile T6 --cases A,B --out results-t6
xdg-open "$share/replay.html"
```

Select the new `results-t6` folder in the viewer. The ament build uses the installed
`ssos_eps` export. The explicit CTest command also reports plain CMake tests.

## Run a standalone comparison

From the repository root after the standalone build:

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
A,A is a repeatability control. Spiral 1 accepts only the bundled versioned profiles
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
- Ctrl+C during simulation returns 130. A committed service violation stays
  `FAIL` even when execution is `CANCELLED`. Without sufficient evidence,
  the verdict remains `UNASSESSED`. Inspect each side’s `summary.json` before
  interpreting a partial run. Only completed pairs can be exported.

The standalone models exclude J2, drag, closed-loop control, actuator
limits, moving surfaces, coolant feedback and detailed radiation. The
receiver color indicates face-average irradiance. There is no inferred
sub-face temperature distribution. These cases do not qualify long-term operation or
replace ROS integration and regression tests.

## Synchronized 3D comparison

The source viewer loads the local scripts under `src/view`. CMake bundles them
into one offline `share/ssos_svc/replay.html` at build time. Open the viewer
and select the entire result directory. Playback reads saved records without rerunning the solver.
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
