# CLAUDE.md

## What this is

Bench-MR (Heiden, Palmieri, Bruns, Arras, Sukhatme, Koenig, "Bench-MR: A Motion Planning Benchmark for
Wheeled Mobile Robots", RA-L 2021): a C++ benchmark that runs sampling-based (OMPL), search-based (SBPL,
Theta*) and forward-propagation planners with different steer functions (Reeds-Shepp, Dubins, POSQ,
continuous-curvature, ...) and post-smoothers (GRIPS, CHOMP, OMPL shortcut/B-spline) on 2D environments
(random/corridor grids, image grids, MovingAI city maps, SVG polygon mazes), and logs per-run metrics
(path found/exact, length, curvature, AOL, clearance, cusps, planning time) as JSON. A Python front-end
(`python/mpb.py`) configures and runs the executable and plots the results (Jupyter notebooks).

## Layout

- `experiments/benchmark.cpp` - main executable `benchmark` (reads a JSON config; without arguments writes
  `benchmark_template.json`). Other targets: `parking`, `smoothing`, `anytime`, `movingAi`, `*_testing`,
  `generate_*_benchmarks`.
- `src/base` (settings `PlannerSettings.h`, environments, `PathStatistics.hpp`), `src/planners` (OMPL wrappers,
  `sbpl/`, `thetastar/`), `src/steer_functions`, `src/fp_models` (kinematic car / single track),
  `src/smoothers` (`grips/`, `chomp/`, `ompl/`), `src/metrics`, `src/utils` (`PathEvaluation.hpp`, `Log.cpp`),
  `src/gui` (optional Qt5 visualizer).
- `third_party/` - git submodules: `chomp` (chomp-multigrid), `steering_functions`, `params`, `collision2d`, `stb`.
- `bin/` - executable output dir + data: `benchmark_template.json`, `image_mazes/`, `moving_ai_scenarios/`,
  `polygon_mazes/`, `sbpl_mprim/`.
- `python/` - `mpb.py` (`MPB`, `MultipleMPB`), `plot_stats.py`, `trajectory.py`, `definitions.py`,
  `benchmark_corridor.py` (CI script), many notebooks.

## Build (upstream)

Dependencies: libccd 1.4 (built with `CCD_FLOAT`), SBPL 1.3.1, OMPL 1.5.0, nlohmann-json, Boost
(serialization, filesystem, system, program_options), Eigen3, freeglut, libpng, expat, cairo; Qt5 optional.

```bash
git submodule update --init
cmake -S . -B build && make -C build -j3 benchmark   # binaries go to bin/
cd bin && ./benchmark ../path/to/config.json
cd python && python3 benchmark_corridor.py          # CI: corridor benchmark + PNG plots
```

## Docker (replication)

- Root `Dockerfile` (upstream, Ubuntu 18.04 + Jupyter Lab) is kept untouched; it no longer builds
  (NodeSource `setup_15.x` repo fails with NO_PUBKEY, and it clones OMPL master instead of 1.5.0).
- `docker/Dockerfile.demo` (Ubuntu 20.04): follows `.circleci/config.yml` (libccd 1.4, SBPL 1.3.1, OMPL 1.5.0
  from source, `make benchmark`), distro Python packages + pip tqdm, non-root user `mpb`. Build with
  `MAKE_JOBS=3` (default).
- `docker/run_demo.py` (default CMD): a reduced `benchmark_corridor.py` through `mpb.py`: corridor grid
  (radius 3, seed 1), Reeds-Shepp (`DEMO_STEER` comma list: one benchmark per steer function), 10 planners x `DEMO_RUNS` (3) runs with `DEMO_TIME` (3 s) max planning time;
  prints a per-planner table, saves `demo_<steer>_results.json`, `demo_<steer>_stats.png`, `demo_<steer>_trajectories.png` into
  `DEMO_OUT` (default: new temp dir) and `[demo] RESULT: PASS|FAIL` (PASS = at least half the planners reach
  the exact goal in at least one run).

```bash
docker build -f docker/Dockerfile.demo -t osrr/robot-motion__bench-mr:demo .
docker run --rm --cpus=3 -v "$PWD/out:/out" -e DEMO_OUT=/out osrr/robot-motion__bench-mr:demo
```
CPU only; no GPU, no ROS, no downloads at run time.
