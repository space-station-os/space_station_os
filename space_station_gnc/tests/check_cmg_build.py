# Copyright 2026 Space Station OS
# SPDX-License-Identifier: Apache-2.0
"""Exercise the package generation rule without ROS or a writable checkout."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

import casadi
import numpy as np


PACKAGE = Path(__file__).resolve().parents[1]
SCRIPT = 'scripts/jacob_cmgs_casadi.py'
CONFIG = 'config/config.json'
OUTPUT = 'generated/ssos_cmg/L_p_func.cpp'
INCLUDE = '#include <ssos_cmg/L_p_func.cpp>'
PROJECT = """cmake_minimum_required(VERSION 3.16)
project(CmgCheck LANGUAGES CXX)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_library(physics_motion SHARED src/probe.cpp)
include(cmake/GenerateCmg.cmake)
add_library(production SHARED src/L_p_func.cpp)
add_library(legacy SHARED tests/L_p_func.cpp)
"""


def build(directory):
    subprocess.run(['cmake', '--build', directory, '--parallel', '2'], check=True)


def compare(directory):
    for name in ('hFunc', 'pseudoInvFunc'):
        reference = casadi.external(name, str(directory / 'libproduction.so'))
        for target in ('physics_motion', 'legacy'):
            candidate = casadi.external(name, str(directory / f'lib{target}.so'))
            for angles in [(0, 0, 0, 0), (0.1, -0.2, 0.3, -0.4), (-0.4, 0.5, 0.6, 0.7)]:
                expected = reference(*angles).full()
                actual = candidate(*angles).full()
                np.testing.assert_allclose(actual, expected, rtol=1e-10, atol=1e-12,
                                           equal_nan=False)
                if not np.isfinite(actual).all():
                    raise ValueError('Non-finite CMG output')
                print(name, target, angles, 'maximum error', np.max(abs(actual - expected)))


def verify(root):
    src = root / 'source'
    if INCLUDE not in (PACKAGE / 'src/physics_motion.cpp').read_text().splitlines():
        raise ValueError('Unexpected production include')
    for path in (CONFIG, SCRIPT, 'cmake/GenerateCmg.cmake',
                 'src/L_p_func.cpp', 'tests/L_p_func.cpp'):
        (src / path).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(PACKAGE / path, src / path)
    (src / 'CMakeLists.txt').write_text(PROJECT)
    (src / 'src/probe.cpp').write_text(INCLUDE + '\n')
    sources = [src, *src.rglob('*')]
    for path in sources:
        path.chmod(0o555 if path.is_dir() else 0o444)

    def configure(directory):
        subprocess.run(['cmake', '-S', src, '-B', directory,
                        f'-DPython3_EXECUTABLE={sys.executable}'], check=True)
        build(directory)

    first, second = root / 'first', root / 'second'
    try:
        with ThreadPoolExecutor(max_workers=2) as pool:
            list(pool.map(configure, (first, second)))
        output = first / OUTPUT
        if output.read_bytes() != (second / OUTPUT).read_bytes():
            raise ValueError('Independent builds generated different files')
        before = output.stat().st_mtime_ns
        build(first)
        if output.stat().st_mtime_ns != before:
            raise ValueError('Unexpected regeneration on incremental build')
        for dependency in (CONFIG, SCRIPT):
            time.sleep(1.1)
            (src / dependency).touch()
            build(first)
            if output.stat().st_mtime_ns <= before:
                raise ValueError(f'No regeneration after touching {dependency}')
            before = output.stat().st_mtime_ns
        compare(first)
    finally:
        for path in sources:
            if path.is_dir():
                path.chmod(0o755)


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as temp:
        verify(Path(temp))
    print('CMG build check passed')
