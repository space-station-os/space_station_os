# Copyright 2026 Space Station OS
# SPDX-License-Identifier: Apache-2.0

# physics_motion includes the generated implementation directly. Order the
# generation before compilation without compiling a second translation unit.
set(cmg_root "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(cmg_dir "${cmg_root}/ssos_cmg")
set(cmg_output "${cmg_dir}/L_p_func.cpp")
set(cmg_script "${CMAKE_CURRENT_SOURCE_DIR}/scripts/jacob_cmgs_casadi.py")
set(cmg_config "${CMAKE_CURRENT_SOURCE_DIR}/config/config.json")

add_custom_command(
  OUTPUT "${cmg_output}"
  COMMAND "${CMAKE_COMMAND}" -E make_directory "${cmg_dir}"
  COMMAND "${Python3_EXECUTABLE}" -B "${cmg_script}" "${cmg_config}" "${cmg_dir}"
  DEPENDS "${cmg_script}" "${cmg_config}"
  COMMENT "Generating CMG functions in the GNC build directory"
  VERBATIM
)
add_custom_target(generate_cmg_functions DEPENDS "${cmg_output}")
add_dependencies(physics_motion generate_cmg_functions)
target_include_directories(physics_motion BEFORE PRIVATE "${cmg_root}")
