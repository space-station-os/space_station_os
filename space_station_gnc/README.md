# space_station_gnc

## CMG code generation

The Python interpreter selected by CMake must provide NumPy and CasADi.
The project Pixi constraint is `>=3.7.2,<4`. Use 3.7.2 to reproduce the
production snapshot at 105807df. After configuring, build `physics_motion`
to generate `generated/ssos_cmg/L_p_func.cpp` under the package build tree.
Changes to the generator or `config/config.json` trigger regeneration.
The configured output name must remain `L_p_func.cpp` with C++ enabled.

The tracked `src/L_p_func.cpp` is a historical reference. The legacy
standalone examples in `tests/` still include their own 3.6.7 snapshot.
They are not registered tests and do not validate the current generator.
Do not use the examples as an equivalence check.

Run the isolated build regression from this package directory with
`python3 tests/check_cmg_build.py`. It requires CMake, a C++ compiler,
NumPy and CasADi. It uses temporary source and build directories.
