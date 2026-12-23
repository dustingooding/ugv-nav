# Build, test and CI

CMake fetches the dependencies: Eigen 3.4, OSQP 1.0, nlohmann/json, cpp-httplib, Catch2 and the MAVLink C library. The
toolchain (GCC 13, CMake, Ninja) comes from the `ugv-nav` Spack environment (see [`spack.yaml`](../spack.yaml)).

```sh
direnv allow                       # or: source .envrc (it also sets CTEST_PARALLEL_LEVEL to the core count)
cmake --preset=gcc-release
cmake --build --preset=gcc-release
ctest --preset=gcc-release           # unit and closed-loop tests, and the operator missions in tests/missions/
ctest --preset=gcc-release-quick   # a sample of the two sweeps below (60 runs), for checks between slices
ctest --preset=gcc-release-sweep   # every vehicle × scenario × terrain × surface against tests/sweep_expectations.txt
ctest --preset=gcc-release-guided  # every X-Maxx combination behind an autopilot (guided_expectations)
ctest --preset=gcc-release-timing  # control rates × actuation delays against tests/timing_expectations.txt (about 20 min)
cmake --build --preset=gcc-release --target timing_table   # the timing results as one table

# Real-time visualizer, then open http://127.0.0.1:8080/
out/build/gcc-release/src/vehicle_sim

# Headless runs: print per-waypoint results and error/solve-time statistics; exit code 0 = objectives met
out/build/gcc-release/src/vehicle_sim --headless --scenario slalom
out/build/gcc-release/src/vehicle_sim --headless --heading 135 --speed 7 --duration 15
out/build/gcc-release/src/vehicle_sim --headless --vehicle warthog --scenario hairpins --csv run.csv
out/build/gcc-release/src/vehicle_sim --headless --vehicle warthog --heading 120 --speed 0   # pivot in place
out/build/gcc-release/src/vehicle_sim --headless --terrain rolling_hills --scenario s_curve
out/build/gcc-release/src/vehicle_sim --headless --terrain ridge --heading 0 --speed 8 --terrain-unaware
out/build/gcc-release/src/vehicle_sim --headless --surface ice --scenario s_curve        # learns the low grip
out/build/gcc-release/src/vehicle_sim --headless --control-rate 100 --sensing-delay 0.01 --actuation-delay 0.02
out/build/gcc-release/src/vehicle_sim --headless --vehicle x_maxx --drive guided --scenario s_curve  # behind an ArduRover autopilot
out/build/gcc-release/src/vehicle_sim --headless --vehicle x_maxx --scenario slalom  # the 1/5-scale RC truck
out/build/gcc-release/src/vehicle_sim --headless --mission tests/missions/two_routes.json  # a scripted operator mission
```

`.envrc` compiles new build directories through the ccache of the Spack environment, and all worktrees of the repo share
the cache. The debug information of a cached object can name the checkout that compiled it
first. To debug with the correct source paths, build with `CCACHE_DISABLE=1`.

GitHub Actions (`.github/workflows/ci.yml`) builds `gcc-release` on each push to `main` and on each pull request. Three
jobs then run the test presets `gcc-release-unit`, `gcc-release-missions` and `gcc-release-quick`. The first two are the
two parts of `gcc-release`. The full, guided and timing sweeps run only locally.
