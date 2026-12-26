#!/usr/bin/env python3
#
# Copyright 2025 Space Station OS
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from casadi import *
import casadi as ca
import numpy as np
import json
import math
import sys
import os

if len(sys.argv) != 3:
    sys.exit("Usage: jacob_cmgs_casadi.py CONFIG OUTPUT_DIRECTORY")
config_path, output_path = sys.argv[1:]

with open(config_path) as f:
    config = json.load(f)

H = config["H"]
beta = math.radians(config["beta_degrees"])

output_filename = config["code_generation"]["output_file"]
use_cpp = config["code_generation"]["enable_cpp"]
if output_filename != "L_p_func.cpp" or use_cpp is not True:
    sys.exit("The CMG build requires L_p_func.cpp with enable_cpp set to true")

delta_1, delta_2, delta_3, delta_4 = ca.MX.sym(
    'delta_1', 1), ca.MX.sym(
        'delta_2', 1), ca.MX.sym(
            'delta_3', 1), ca.MX.sym(
                'delta_4', 1)

delta = ca.horzcat(delta_1, delta_2, delta_3, delta_4)

r1 = ca.vertcat(-cos(beta) * sin(delta_1),
                cos(delta_1), sin(beta) * sin(delta_1))
r2 = ca.vertcat(-cos(delta_2), -cos(beta) *
                sin(delta_2), sin(beta) * sin(delta_2))
r3 = ca.vertcat(cos(beta) * sin(delta_3), -
                cos(delta_3), sin(beta) * sin(delta_3))
r4 = ca.vertcat(
    cos(delta_4),
    cos(beta) *
    sin(delta_4),
    sin(beta) *
    sin(delta_4))

h = H * (r1 + r2 + r3 + r4)
hFunc = Function('hFunc', [delta_1, delta_2, delta_3, delta_4], [h])

jacob = jacobian(h, delta)

pseudoInv_par = (jacob @ jacob.T)
pseudoInv_par_inverse = inv(pseudoInv_par)

pseudoInv = jacob.T @ pseudoInv_par_inverse
pseudoInvFunc = Function(
    'pseudoInvFunc', [
        delta_1, delta_2, delta_3, delta_4], [pseudoInv])

opts = dict(cpp=use_cpp)
C = CodeGenerator(output_filename, opts)
C.add(pseudoInvFunc)
C.add(hFunc)
os.chdir(output_path)
C.generate()
# pseudoInvFunc.generate('L_p_func.cpp', opts)
