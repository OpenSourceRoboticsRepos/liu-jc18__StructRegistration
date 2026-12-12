# CLAUDE.md

## What this is

StructRegistration: the C++ code of J. Liu, Y. Liu, Z. Meng, "Point cloud registration leveraging
structural regularity in Manhattan world", IEEE RA-L 2022 (doi 10.1109/LRA.2022.3185782).
Point-to-GMM registration with EM. The target map is a hierarchical GMM (3 levels, 8 children
per node, 584 components). Some leaf components are flagged as lying on one of the Manhattan-world
planes. The E step uses those planes (structural alignment, `StructAlignment`) until the rotation
update is small, then switches to plain GMM EM (`RegEstep`/`RegMstep`).

## Build

Dependencies: Eigen3, PCL (1.7/1.8 tested; `-std=c++11` is hard-coded, so PCL >= 1.10 needs a
patched flag), yaml-cpp, OpenMP.

    mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j

Outputs go into the source tree: `lib/libstruct_reg.so` and `examples/structreg` (this overwrites
the prebuilt binary tracked in git).

## Run

    ./examples/structreg data/euroc.yaml

`data/euroc.yaml` has `base_path` (default `data/room1/`) and `TestNumber` (source scan id 0..6).
The demo loads `target.pcd` (only for display), `<id>.pcd` (source), `GMM.txt`, `PlaneFlag.txt`,
`Planes.txt` and `<id>.txt` (ground truth pose, 9 rotation values then 3 translation values). It prints the
estimated transform, the time and `Err_angle`/`Err_t`, then opens a PCLVisualizer window (blocks).
The pre-processing tool that makes the GMM/plane files from a map (`examples/PrepareData.cpp`)
is empty upstream ("coming soon").

## Architecture

- `src/Register.cpp`: `Register` class: `run()` (EM loop, max 200 iterations), `StructAlignment`
  (plane-aware E step plus closed-form Manhattan frame rotation/translation), `RegEstep`, `RegMstep`.
- `src/GaussComp.cpp`: Gaussian component (weight, mean, covariance, pdf).
- `src/PlaneFitting.cpp`: plane fitting helpers.
- `src/utils.cpp`: loaders for GMM, plane flags, plane priors and ground-truth poses.
- `examples/demo.cpp`: the registration demo above.
- `data/room1/`: target GMM + 7 source scans (about 33k points each) with ground truth.

## Docker (replication)

- `Dockerfile`: Ubuntu 18.04 (PCL 1.8, VTK 6.3, CMake 3.10). Builds the library and
  `examples/structreg`, then `docker/headless_demo.cpp` into `examples/structreg_headless`.
  Runs as the non-root user `structreg`.
- `docker/headless_demo.cpp`: same pipeline as `examples/demo.cpp` without the viewer. Loops over
  scans 0..6 and checks the error against thresholds (default 2 deg / 0.10 m).
- `docker/run_demo.sh`: default CMD. Data dir from `STRUCTREG_DATA` (default `/structreg/data/room1`).

    docker build -t osrr/liu-jc18__structregistration:demo .
    docker run --rm osrr/liu-jc18__structregistration:demo     # ends with [demo] RESULT: PASS|FAIL

CPU only; no GPU needed.
