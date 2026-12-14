# Configuration documents for the control-side parameters. A deployed vehicle reads its controller description with
# this library and the control library alone: it has no simulation symbols.
add_library(
  vehicle_config
  fields.cpp
  document.cpp)
add_library(config::config ALIAS vehicle_config)
target_include_directories(vehicle_config PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vehicle_config PUBLIC control::control nlohmann_json::nlohmann_json)
target_compile_options(vehicle_config PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
