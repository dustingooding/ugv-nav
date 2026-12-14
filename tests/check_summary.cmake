# Runs a short headless drive with --summary and checks the summary file: one header line and one row that names the
# run, its timing, its result and the configuration layers over the shipped files. Called by CTest with VEHICLE_SIM and OUTPUT set.
file(REMOVE "${OUTPUT}")
execute_process(
  COMMAND "${VEHICLE_SIM}" --headless --scenario s_curve --duration 3 --control-rate 100 --sensing-delay 0.01
          --actuation-delay 0.02 --set simulation.seed=7 --summary "${OUTPUT}"
  OUTPUT_QUIET)
if(NOT EXISTS "${OUTPUT}")
  message(FATAL_ERROR "no summary file at ${OUTPUT}")
endif()
file(STRINGS "${OUTPUT}" lines)
list(LENGTH lines count)
if(NOT count EQUAL 2)
  message(FATAL_ERROR "expected 2 lines, got ${count}: ${lines}")
endif()
list(GET lines 0 header)
list(GET lines 1 row)
set(expected_header
  "vehicle,scenario,terrain,surface,control_rate_hz,sensing_delay_ms,actuation_delay_ms,result,max_lateral_m,rms_lateral_m,max_speed_error_mps,waypoints_passed,first_lap_s,config")
if(NOT header STREQUAL expected_header)
  message(FATAL_ERROR "header: ${header}")
endif()
if(NOT row MATCHES "^f150,s_curve,flat,dry,100\\.0,10\\.0,20\\.0,FAIL,[0-9.]+,[0-9.]+,[0-9.]+,[0-9]+,,simulation\\.seed=7$")
  message(FATAL_ERROR "row: ${row}")
endif()
