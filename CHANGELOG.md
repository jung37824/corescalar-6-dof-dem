# Changelog — CoreScalar DEM Engine (`cs_dem`)

All notable milestones for the `CoreScalar DEM Engine` commercial OEM SDK are documented in this file.

## [1.0.0] — 2026-12-24 (Official Commercial OEM SDK Release)

### Core Architecture & Frozen Public ABI
- **Strict ISO C99 Clean-Sheet Kernel:** Built with `-std=c99 -O3 -fno-fast-math -Wall -Wextra -Werror -pedantic -Wstack-usage=1024`, zero `libstdc++` dependency, zero POSIX file I/O symbols, `0 B` `.data/.bss` static globals, and Full RELRO + BIND_NOW ELF hardening.
- **Zero-Heap Static Arena:** 64-byte aligned caller-owned workspace (`494.75 KB` Lite / `7.40 MB` Pro) audited for `0 B` dynamic heap allocations (`--wrap=malloc/calloc/realloc/free` in C and global `operator new/delete` hooks in C++17).
- **15-Symbol Public ABI (`ABI 0x00010000`, `CS_DEM_1.0`):** Full 7-engine single-translation-unit coexistence with `cs_nav`, `cs_ins`, `cs_io`, `cs_leo`, `cs_adcs`, and `cs_path` (binary-identical 24-byte `license_blob_t`).
- **Peak Per-Function Stack:** Audited at `752 B` across all four compiled variants (`<= 1,024 B` safety ceiling).

### Physics Capabilities & Multi-Backend Execution
- **6-DOF Multi-Shape Granular Bodies:** Spheres, Capsules, and Multi-Sphere Clumps (2–8 sub-spheres) with exact continuous-time `0.0000 mm` non-penetration audited in FP64.
- **Industrial Kinematic Boundaries & 6-Axis Wrenches:** Infinite/finite Planes, hollow/solid Cylinders & Conical Frustums (hoppers, rotating drums), Capsules, and Oriented Bounding Boxes (OBB baffles, blades, robot gripper jaws) with time-averaged 6-axis reaction force and torque readout.
- **Material-Pair Contact Table & Meshless Fluid Drag:** Pairwise static/dynamic friction, restitution, rolling resistance, bounded wet cohesion, and optional anisotropic fluid/vortex drag coupling without CFD meshes.
- **Multi-Backend Single ABI:** `CPU_C99` (Tier 1 deterministic FP64), `CPU_MT` (Tier 2A thread-count-invariant deterministic `pthreads`), and `CUDA` / `CUDA_EMU` (Tier 2B strict IEEE-754 FP32 with independent FP64 clearance audit).

### OEM Bindings, Examples & Independent Verification
- **Header-Only Co-Simulation Bridges (`include/cs_dem_cosim_bridge.h`):** Zero-copy adapters for ROS 2, MuJoCo, Unity (handedness & power/norm-preserving), and ESKF NED↔ENU, plus Stale-Hold kinematic runaway protection.
- **Language Bindings & Build Templates:** Zero-heap C++17 RAII header (`bindings/cpp/cs_dem_raii.hpp`), pure-stdlib Python 3 `ctypes` wrapper (`bindings/python/corescalar_dem.py`), and external-linking `examples/CMakeLists.txt`.
- **Verification Gates:** `12/12` SIL suites PASS, `24/24` build/security/determinism audit gates PASS, and multi-engine Colab benchmarks verified against **MFiX-DEM (Zenodo 19691595)**, **PLA Hopper (PMC9837167)**, **MuJoCo 4.2.0**, and **LAMMPS GRANULAR**.
