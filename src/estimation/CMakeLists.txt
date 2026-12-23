add_library(vehicle_estimation clock_mapping.cpp navigation_filter.cpp replaying_filter.cpp slope_estimator.cpp start_at_rest.cpp
  state_estimator.cpp)
add_library(estimation::estimation ALIAS vehicle_estimation)
target_include_directories(vehicle_estimation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vehicle_estimation PUBLIC control::control)
target_compile_options(vehicle_estimation PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
