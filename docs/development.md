# Build, test and CI

CMake fetches the dependencies: Eigen 3.4, [merit](https://github.com/dustingooding/merit), nlohmann/json,
cpp-httplib and the MAVLink C library. The tests also need Catch2, and DAQP 0.12.1 and OSQP 1.0 as references of the QP
solver. CMake also downloads the released binary of MuJoCo 4.2.0 for Linux on x86_64. The build works on no other platform.

The build needs GCC 13, CMake and Ninja. On the development machine, they come from the `ugv-nav` Spack environment (see
[`spack.yaml`](../spack.yaml)). `.envrc` activates it from the Spack installation in `/data/spack`. On another machine,
change that path, or put the three tools on the `PATH` and skip the first command.

Each build also needs the Ada tools: see [Ada tools](#ada-tools).

```sh
direnv allow                       # or: source .envrc (it also sets CTEST_PARALLEL_LEVEL to the core count)
cmake --preset=gcc-release
cmake --build --preset=gcc-release
ctest --preset=gcc-release           # unit and closed-loop tests, and the operator missions in tests/missions/
ctest --preset=gcc-release-proof   # only the proof of the Ada library (it is also a part of gcc-release)
ctest --preset=gcc-release-quick   # a sample of the two sweeps below (88 runs), for checks between slices
ctest --preset=gcc-release-sweep   # the runs of tests/sweep_expectations.txt, and runs with noisy and realistic sensors and on MuJoCo
ctest --preset=gcc-release-guided  # the runs of tests/guided_expectations.txt: the X-Maxx behind an autopilot
ctest --preset=gcc-release-timing  # the runs of tests/timing_expectations.txt: control rates and actuation delays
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
out/build/gcc-release/src/vehicle_sim --headless --vehicle x_maxx --plant mujoco --scenario slalom  # on sprung wheels, on MuJoCo
out/build/gcc-release/src/vehicle_sim --headless --mission tests/missions/two_routes.json  # a scripted operator mission
out/build/gcc-release/src/vehicle_sim --batch examples/batch.json --jobs 8  # many runs, one line of JSON each (see batch-runs.md)
```

The sweeps cover these combinations of vehicle, scenario, terrain and surface:

| Preset | Combinations | Not covered |
|---|---|---|
| `gcc-release-sweep` | 543: three vehicles, five scenarios, six terrains and six surfaces, and `cliffs` on the dry `circuit` | The other 87 combinations with `cliffs` |
| `gcc-release-guided` | 180: the X-Maxx on five scenarios, six terrains and six surfaces | `cliffs` |

Each headless drive of `vehicle_sim` has labels for the vehicle, the plant and the objective. Several `-L` options select the
tests that have all of these labels:

```sh
cd out/build/gcc-release
ctest -L f150 -L mujoco               # the F-150 on MuJoCo
ctest -L x_maxx -L mission            # the missions of the X-Maxx, on both plants
ctest -L warthog -LE "sweep|timing"   # all drives of the Warthog but the sweeps
```

| Label | Values |
|---|---|
| Vehicle | `f150`, `x_maxx` (direct and behind its autopilot), `warthog` |
| Plant | `built_in`, `mujoco` |
| Objective | `mission`, `heading` (a heading command), `sweep`, `guided`, `timing`, `rollover` |

The quick sample also has the label `quick`. The Catch2 tests and the checks of the command line have no vehicle label. To add a
drive, use `add_drive_test` (`tests/drive_tests.cmake`), which sets the name and the labels.

The wall time depends on the machine and on `CTEST_PARALLEL_LEVEL`. In the timing sweep, a 120 s run at 1000 Hz takes
about 6 min.

`.envrc` compiles new build directories through the ccache of the Spack environment, and all worktrees of the repo share
the cache. The debug information of a cached object can name the checkout that compiled it
first. To debug with the correct source paths, build with `CCACHE_DISABLE=1`.

GitHub Actions (`.github/workflows/ci.yml`) builds `gcc-release` on each push to `main` and on each pull request. It
uses the GCC 13, CMake and Ninja of the `ubuntu-24.04` image, not Spack, and the Ada tools from Alire. Four jobs then run
the test presets `gcc-release-unit`, `gcc-release-missions`, `gcc-release-proof` and `gcc-release-quick`. The first three
are the three parts of `gcc-release`.
The full, guided and timing sweeps run only locally.

Each CI run saves a compiler cache with the objects of its build only (about 230 MB), and then deletes the older compiler
caches of the same branch or pull request. The Ada tools have their own cache, which changes only with their versions.

## MuJoCo

`src/mujoco_simulation/` holds the simulated bodies on the physics engine [MuJoCo](https://mujoco.org) 4.2.0. With
`--plant mujoco`, or `"plant_model": "mujoco"` in the settings, the F-150 and the X-Maxx drive on it, the X-Maxx
also behind its autopilot.

- CMake downloads the released binary for Linux on x86_64 (29 MB) and checks its SHA-256. It needs no GPU.
- The build copies the library (8 MB) to `lib/` in the build directory. Programs load it from there.
- The drives on MuJoCo are missions and sweep runs like those on the built-in plant, with no exact numbers. Their names end
  with `on mujoco`. After a change that concerns MuJoCo, run them all with `ctest -L mujoco` in the build directory.
- Results are the same bits only on one processor architecture and one version of MuJoCo. Change the version in a commit
  of its own, with its hash, in `cmake/Dependencies.cmake`.

`compare_plants` drives the X-Maxx on the axle model and on MuJoCo, with the same controller, courses and seed, and prints
one line of CSV for each drive. Its arguments are the sensor set and the seconds of each drive:

```sh
cmake --build --preset=gcc-release --target compare_plants
$(find out/build/gcc-release -name compare_plants -type f) rtk 60
```

## Recorded QPs

`record_qps` records QPs that the MPC solves in simulated drives, with the answers of the solver, in one HDF5 file. The
tests of the repo [merit](https://github.com/dustingooding/merit) use this file, and `docs/problem.md` there defines its
layout. The option `UGV_NAV_BUILD_QP_RECORDER` turns the tool and its tests on. It is off by default, and it needs the
Ubuntu package `libhdf5-dev`. Its drives have a cap of 100 iterations for each solve and no check of the solutions, so that
it finds QPs at the cap (`cap`): with the cap of the vehicles, no known drive has one. The arguments are the file and the QPs to record. Without the QPs, it records 96 of
them:

```sh
cmake --preset=gcc-release -DUGV_NAV_BUILD_QP_RECORDER=ON
cmake --build --preset=gcc-release --target record_qps
$(find out/build/gcc-release -name record_qps -type f) out/recorded.h5 f150_warm=2 warthog_cap=1
```

## Ada tools

`src/assured/` holds the parts of the vehicle software that are proven, in SPARK, the provable subset of Ada. CMake calls
`gprbuild`, which makes the static library `libassured.a`. A C++ header in `src/assured/include/` wraps its C interface.

The dependency `merit` also needs these tools, GNATprove included: its build uses a library that comes with GNATprove. Its
proof runs in its own repo, not here.

The tools come from [Alire](https://alire.ada.dev), the package manager of Ada. All other tools come from Spack. The
installation needs no root rights and about 1.3 GB in `~/.alire`:

```sh
mkdir /tmp/alire && cd /tmp/alire
curl -LO https://github.com/alire-project/alire/releases/download/v2.1.1/alr-2.1.1-bin-x86_64-linux.zip
echo "09c66bcd8c35dd4b97b72c3d9b76e44caa6964a2db35aba069f396f00f1f64c7  alr-2.1.1-bin-x86_64-linux.zip" | sha256sum -c
unzip alr-2.1.1-bin-x86_64-linux.zip && install bin/alr ~/.local/bin/
alr install gnat_native=16.1.0 gprbuild=26.0.1 gnatprove=16.1.0   # Alire checks the SHA-256 of each download
```

Do not put `~/.alire/bin` on the `PATH`. It also holds a `gcc` and a `g++` 16, which would replace the compiler of the C++
code. CMake looks in `~/.alire/bin` first, then on the `PATH`.

- **Without gprbuild,** the configuration stops with a message: each build needs the proven parts.
- **Without GNATprove,** `merit` does not build.

`ctest --preset=gcc-release-proof` runs the proof. It fails on each check that GNATprove cannot prove. To see all checks,
also the proven ones, or to use more effort, call GNATprove directly:

```sh
~/.alire/bin/gnatprove -P src/assured/assured.gpr -XASSURED_BUILD_DIR=$PWD/out/build/gcc-release/src/assured \
  -j0 --report=all --level=4
```

A new Ada file must be in the `DEPENDS` list of `src/assured/CMakeLists.txt`, so that a change to it builds the library
again.

These rules keep the library independent of the Ada run-time library:

- `assured.adc` forbids exceptions, the heap, the secondary stack and elaboration code. The compiler refuses a unit that
  breaks a rule.
- A test makes sure that the library uses no symbol from outside.
- `-ffp-contract=off` makes each floating-point operation round as SPARK assumes, on all processors.
- A `double` crosses the interface as its 64 raw bits. The Ada code makes a number of them only after a check with
  `'Valid`, because SPARK assumes that each floating-point number is finite.
