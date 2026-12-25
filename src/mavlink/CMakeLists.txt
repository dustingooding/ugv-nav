# The MAVLink boundary of the companion computer: the guided setpoint and the autopilot telemetry as MAVLink v2
# frames, with the conversions between the map frame and NED. The simulated autopilot uses it too.
add_library(mavlink_link autopilot_clock.cpp autopilot_estimate.cpp codec.cpp telemetry_receiver.cpp)
add_library(mavlink_link::link ALIAS mavlink_link)
target_include_directories(mavlink_link PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mavlink_link PUBLIC control::control mavlink::headers)
target_compile_options(mavlink_link PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
