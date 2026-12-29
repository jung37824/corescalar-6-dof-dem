# CoreScalar DEM Engine (`cs_dem` v1.0.0)

**[English](README.md) | [한국어 (Korean)](README_KR.md)**

**Deterministic, Zero-Heap, Pure C99 Hard-Contact (`0.0000 mm`) 6-DOF Discrete Element Method (DEM) & Granular-Tool Interaction OEM Kernel**  
Developed by **CoreScalar Inc.** *(NVIDIA Inception Program Member)* | Patent Pending

[![Language](https://img.shields.io/badge/Language-ISO%20C99%20(Strict)-blue.svg)](#product-profiles--verified-architecture-guarantees)
[![ABI](https://img.shields.io/badge/Public%20ABI-15%20Symbols%20(v1.0.0)-blue.svg)](#public-c99-abi--oem-integration)
[![Heap](https://img.shields.io/badge/Dynamic%20Heap-0%20Bytes%20(Audited)-brightgreen.svg)](#product-profiles--verified-architecture-guarantees)
[![Stack](https://img.shields.io/badge/Max%20Stack-752%20B%20(%E2%89%A4%201%20KB)-brightgreen.svg)](#product-profiles--verified-architecture-guarantees)
[![Non-Penetration](https://img.shields.io/badge/FP64%20Audit-0.0000%20mm%20Non--Penetration-brightgreen.svg)](#executive-benchmark-summary-google-colab-x86_64-2-vcpu-external-fp64-auditor)
[![SIL Gate](https://img.shields.io/badge/SIL%20Verification-12%2F12%20PASS-brightgreen.svg)](#software-in-the-loop-sil-verification-1212-pass-2424-audit-gates)

> **Core Technology Overview:**  
> `CoreScalar DEM Engine` replaces global $6N \times 6N$ sparse contact matrices, dynamic heap containers, and soft-spring penalty overlap with CoreScalar's proprietary **analytical scalar-vector contact formulation** and **continuous-time non-penetrating hard-contact solver**. It executes strictly inside a caller-owned, 64-byte aligned static memory arena (`0 B` runtime heap, `0 B` `.data/.bss`, `100 KB` Linux shared library) with independent FP64 verification of **`0.0000 mm` non-penetration** across spheres, capsules, multi-sphere clumps, and industrial kinematic boundaries.

> **IP Protection & On-Request Encrypted Binary Notice:**  
> `CoreScalar DEM Engine` is proprietary, patent-pending OEM software developed by **CoreScalar Inc.** To protect pending patent intellectual property, **no core engine source code or prebuilt binaries are hosted in this public repository.** This repository publishes verified real-dataset and competitor benchmarks (JSON/CSV), 300 DPI performance charts, the frozen 15-symbol public C99 ABI headers (`include/`), pure-ABI OEM language bindings (`bindings/cpp`, `bindings/python`), and standalone integration examples (`examples/`).  
> Qualified industrial, robotics, aerospace, heavy-equipment, and CAE engineering teams may request a **serialized, AES-256 encrypted evaluation binary package** (`Linux x86_64`, `Linux ARM64/Jetson`, `Windows x64`, or embedded RTOS/CUDA builds) at **`k.jung@corescalar.com`**. See [`SECURITY_AND_EVALUATION.md`](SECURITY_AND_EVALUATION.md).

---

## Executive Benchmark Summary (Google Colab x86_64, 2 vCPU, External FP64 Auditor)

All competitor benchmarks were executed under identical initial-state JSONs and matched material parameters against **MuJoCo 4.2.0** (`Newton`, `CG`, `PGS`) and **LAMMPS GRANULAR** (`7 Feb 2024 - Update 1`), and scored independently by an engine-agnostic FP64 geometric auditor (`external_fp64_auditor.py`, 6/6 unit tests PASS). Both CoreScalar strengths and known physical trade-offs are reported transparently.

### 1. Real & Public Dataset Verification (`DS-3` MFiX-DEM 6-DOF & `DS-2` PLA Conical Hopper)

![Real & Public Dataset Verification](docs/charts/fig1_real_dataset_accuracy.png)

| Benchmark Suite | CoreScalar DEM v1.0.0 | MuJoCo 4.2.0 | LAMMPS GRANULAR | Engineering Takeaway |
| :--- | :---: | :---: | :---: | :--- |
| **DS-3 60-Sphere Gravity Box** *(Zenodo 19691595, 1,500 frames)* | RMSE **`2.93–3.04 mm`**, Pen **`0.00 um`**, Load Err **`1.25%`** | RMSE `3.55–3.93 mm`, Pen `63.0–82.7 um`, Load Err `4.92–20.84%` | RMSE `2.63–2.87 mm`, Pen `56.8–60.5 um`, Load Err `2.10–9.85%` | Lowest floor-load equilibrium error & strict `0.00 um` separation; lower RMSE than MuJoCo. |
| **DS-2 PLA Conical Hopper** *(PMC9837167, `N=200`, `1.0 s`)* | `200/200` discharged, `MDR 0.2308 kg/s` (dt-invariant), Pen **`0.00 um`** | `200/200` discharged, `MDR 0.2727 kg/s`, Pen **`575–745 um`** | **Diverged** (`region union` seam escape) | Analytical hollow frustum boundary maintains `0.00 um` wall/particle clearance. |
| **DS-3 1-Sphere 45° Oblique Bounce** *(e=0.90 soft-spring ref)* | Spin err **`20.2%`**, Pen **`0.00 um`**, normal `v_z` damped (`+0.30` vs `+1.27 m/s`) | Spin err `64.4%`, Pen `684 um`, `v_z = +1.275 m/s` | Spin err `45.2%`, Pen `684 um`, `v_z = +1.272 m/s` | Superior friction-spin coupling & `0.00 um` gap; **known trade-off:** higher normal rebound damping on highly elastic (`e ≥ 0.90`) soft-spring bounces. |

---

### 2. Hard-Contact Industrial Stress Suites (High-Speed 3-Shape, 100:1 Mass Ratio, 100 Hz Gripper)

![Hard-Contact Stress Benchmarks](docs/charts/fig2_stress_penetration_stability.png)

| Stress Scenario | CoreScalar DEM v1.0.0 (`dt = 2 ms`) | MuJoCo 4.2.0 (`Newton / CG / PGS`) | LAMMPS GRANULAR |
| :--- | :--- | :--- | :--- |
| **S1. 3-Shape Drop (`v0 = -4 m/s`, `N=48`)** *(Sphere + Capsule + 2-Sphere Clump)* | **`0.00 um`** (0 div, `2.11 s` @ `2 ms`, `1.46 s` @ `1 ms`) | `2 ms`: **`3,327–3,333 um`** (`0.04–0.06 s`)<br>`0.5 ms`: **`1,452–1,453 um`** (`0.14–0.33 s`) | N/A *(spheres only)* |
| **S1. Extreme Impact (`v0 = -20 m/s`, `N=48`)** | **`0.00 um`** (0 div, `1.46 s` @ `2 ms`) | `2 ms`: **3/3 NaN DIVERGED**<br>`0.5 ms`: Nwt `2,446 um`, CG `19,478 um`, PGS **NaN** | N/A *(spheres only)* |
| **S2. 100:1 Mass / 4:1 Radius Stack (`N=18`)** *(Ref Floor Weight `42.365 N`)* | **`0.00 um`**, `Fz = 42.3647 N` (**`0.000%` err**, `0.441 s`) | `2 ms`: `99.4 um`, `0.81–2.71%` err (`0.04–0.07 s`)<br>`0.5 ms`: `26.5 um`, `0.11–0.77%` err (`0.12–0.21 s`) | `0.1 ms`: `392.3 um`, `0.000%` err (`0.450 s`)<br>`2 ms`: **DIVERGED** |
| **S3. 2-Jaw OBB Gripper Co-Sim (`100 Hz`)** *(Target Lift `> 40 mm`, Budget `10 ms/frame`)* | **LIFT PASS (`57.56 mm`)**, **`0.00 um`**, **`0.149 ms/frame`** (67× RT margin) | `margin=0 / 0.8 mm / squeeze`: **Slipped (`15.00 mm`)**, `51–200 um` pen *(mocap lacks native velocity-friction injection)* | N/A *(no kinematic OBB jaw)* |

---

### 3. Scalability (`N = 256` to `4,096`), Memory Footprint & Bitwise Determinism

![Scalability and Penetration Audit](docs/charts/fig3_scaling_throughput.png)

![Embedded Memory, Binary Size and Determinism](docs/charts/fig4_memory_footprint.png)

| Scale (`N`, `T=0.10 s`) | CoreScalar `CPU_C99` (`dt=2.5 ms`) | MuJoCo 4.2 `Newton` (`dt=2.5 ms`) | LAMMPS GRANULAR (`0.2 ms` / `2.5 ms`) |
| :---: | :--- | :--- | :--- |
| **`256`** | `0.632 s` · **`0.00 um`** · RSS `31.9 MB` *(Arena `0.43 MB`)* | `0.663 s` · `5,140.5 um` · RSS `71.2 MB` | `0.442 s` (`514.1 um`, RSS `48.1 MB`) / `2.5 ms` **DIV** |
| **`1,024`** | **`2.742 s`** · **`0.00 um`** · RSS **`33.4 MB`** *(Arena `1.43 MB`)* | `45.499 s` · `7,287.3 um` · RSS `207.0 MB` | **`0.562 s`** (`911.1 um`, RSS `49.3 MB`) / `2.5 ms` **DIV** |
| **`4,096`** | **`16.111 s`** · **`0.00 um`** · RSS **`40.7 MB`** *(Arena `5.69 MB`)* | **TIMEOUT (`> 180 s`)** | **`1.115 s`** (`2,306.6 um`, RSS `51.9 MB`) / `2.5 ms` **DIV** |

- **CoreScalar vs. MuJoCo:** Scales nearly linearly $O(N)$ — **16.6× faster at `N = 1,024`**, **6.2× lower Peak RSS**, **526× smaller deployable binary (`100 KB` `.so` vs. `51.5 MB` package)**, and completes `N = 4,096` in `16.1 s` with `0.00 um` penetration where MuJoCo times out (`> 180 s`).
- **CoreScalar vs. LAMMPS:** For pure spherical beds at small explicit timesteps (`0.2 ms`), LAMMPS achieves higher raw throughput (`1.12 s` at `N = 4,096`), but allows up to `2.31 mm` overlap (23% of particle radius) and diverges immediately at macro-timesteps (`2.5 ms`).
- **Bitwise Determinism (`SHA-256` Audited):** 100% bit-exact across dirty arena scrubs (`0xAA` vs. `0x55`) on `CPU_C99`, `CPU_MT` (`T=1` vs. `T=2/4`), and `CUDA_EMU` (strict IEEE-754 FP32).

---

## Product Profiles & Verified Architecture Guarantees

| Feature / Specification | **Tier 1 Lite** (`libcs_dem_lite`) | **Tier 1 Pro** (`libcs_dem_cpu`) | **Tier 2A MT / 2B CUDA** (`libcs_dem_mt` / `cuda`) |
| :--- | :--- | :--- | :--- |
| **Target Deployment** | Edge / HIL / Embedded RTOS / Robotics | Industrial Digital Twins / CAE / Co-Sim | Multi-Core Servers (`>= 4` cores) / NVIDIA GPUs |
| **Static Arena Footprint (64B Aligned)** | **`494.75 KB`** (`N=512`, `B=32`) | **`7.40 MB`** (`N=8,192`, `B=128`) | Caller-owned static host + persistent GPU arena |
| **Linux x86_64 `.so` Binary Size** | **`100.1 KB`** (`102,600 B`) | **`100.1 KB`** (`102,600 B`) | **`112.5 KB`** (MT) / **`152.9 KB`** (CUDA_EMU) |
| **Dynamic Heap Allocations** | **`0 B`** *(`--wrap` audited)* | **`0 B`** *(`--wrap` audited)* | **`0 B`** host runtime heap (`0` per-frame `cudaMalloc`) |
| **Static `.data + .bss` Globals** | **`0 B`** *(100% re-entrant)* | **`0 B`** *(100% re-entrant)* | **`0 B`** *(100% re-entrant)* |
| **Peak Per-Function Stack** | **`752 B`** *(Limit `≤ 1,024 B`)* | **`752 B`** *(Limit `≤ 1,024 B`)* | **`752 B`** *(Limit `≤ 1,024 B`)* |
| **Exported C99 ABI Symbols** | Strictly **`15`** (`CS_DEM_1.0`) | Strictly **`15`** (`CS_DEM_1.0`) | Strictly **`15`** (`CS_DEM_1.0`) |
| **Hardening & Dependencies** | Full RELRO + BIND_NOW, `libc`/`libm` only | Full RELRO + BIND_NOW, `libc`/`libm` only | Full RELRO + BIND_NOW, zero `libstdc++` |
| **Supported Shapes & Boundaries** | Sphere, Capsule, Clump (2–8); Plane, Cylinder/Cone, Capsule, OBB | Full shapes + 6-axis reaction wrench + anisotropic fluid/vortex drag | Identical ABI + independent FP64 clearance audit |

### Software-in-the-Loop (SIL) Verification (`12/12 PASS`, `24/24` Audit Gates)
All 12 industrial SIL scenarios (`SIL-01` through `SIL-12`) pass with zero warnings (`-std=c99 -O3 -fno-fast-math -Wall -Wextra -Werror -pedantic`), zero heap calls (`--wrap` C and `new/delete` C++17 hooks), and `0.0000 mm` FP64 clearance:
- `SIL-01..03, 09`: Mixed 3-shape high-speed drop, 100:1 mass-ratio / 4:1 radius-ratio stack (`0.000%` load error), bounce/friction/cohesion laws, dirty-arena (`0xAA`/`0x55`) SHA-256 determinism.
- `SIL-04..08`: Conical hopper & angle of repose, rotating drum with 4 lifters (`1.03%` reaction error), wet cohesive powder arching & tensile lift, excavator/gripper co-simulation with Stale-Hold runaway guard (`0.0000 mm`), meshless anisotropic fluid/vortex drag.
- `SIL-10..12`: `N = 4,096` polydisperse 3-shape cross-backend audit (`CPU_C99 / CPU_MT / CUDA_EMU`), 36-case ABI/NaN/Inf/capacity/license fault-injection matrix (`0` crashes) + `30 m/s` extreme impact, 500-frame long-horizon drift (`0.000%`) & ROS 2 / Unity / ESKF zero-copy bridge invariance.

---

## Public C99 ABI & OEM Integration

The frozen public headers (`include/cs_dem.h`, `include/cs_dem_presets.h`, `include/cs_dem_cosim_bridge.h`) comply with the **CoreScalar 7-Engine Common ABI** (coexisting in a single translation unit with `cs_nav`, `cs_ins`, `cs_io`, `cs_leo`, `cs_adcs`, and `cs_path` with zero symbol or macro collisions).

```c
#include "cs_dem.h"
#include "cs_dem_presets.h"

/* 1. Query exact 64-byte aligned arena size (0 B dynamic heap) */
cs_dem_cfg_t cfg;
cs_dem_mat_pair_t mat;
cs_dem_field_cfg_t fld;
cs_dem_apply_preset(CS_DEM_PRESET_HOPPER_POWDER, &cfg, &mat, &fld);

size_t bytes = cs_dem_workspace_size(&cfg);
/* Allocate caller-owned 64B-aligned static buffer & initialize */
cs_dem_ctx_t *ctx = NULL;
cs_dem_init(arena_buf, bytes, &cfg, &license_blob, &ctx);

/* 2. Register material pairs, field, bodies, and kinematic boundaries */
cs_dem_set_material_pair(ctx, 0, 0, &mat);
cs_dem_set_field(ctx, &fld);
cs_dem_set_bodies(ctx, bodies, n_bodies);
cs_dem_set_boundaries(ctx, boundaries, n_boundaries);

/* 3. Step deterministic frame & read 6-axis boundary reaction wrenches */
cs_dem_step_frame(ctx, &state_soa, 0.01 /* dt_frame_s */, 5 /* substeps */,
                  wrenches_out, &stats_out);
```

- **Language Bindings Included:** Zero-heap C++17 RAII header (`bindings/cpp/cs_dem_raii.hpp`, `new=0, del=0`) and zero-dependency Python 3 `ctypes` wrapper (`bindings/python/corescalar_dem.py`, optional NumPy zero-copy view).
- **Co-Simulation Bridges (`include/cs_dem_cosim_bridge.h`):** Header-only adapters for **ROS 2**, **MuJoCo**, **Unity** (left-handed Y-up conversion with power/norm preservation), and **ESKF NED↔ENU** with Stale-Hold kinematic runaway protection.

---

## Repository Structure (Public Release)

```text
CoreScalar_DEM_v1.0.0_GitHub_Public/
├── README.md                              # English overview & benchmark scorecard
├── README_KR.md                           # Korean documentation mirror
├── LICENSE                                # Proprietary & Commercial Evaluation License
├── SECURITY_AND_EVALUATION.md             # IP security & AES-256 encrypted PoC policy
├── CHANGELOG.md                           # v1.0.0 release notes
├── SHA256SUMS.txt                         # Cryptographic manifest of all public files
├── include/
│   ├── cs_dem.h                           # Frozen 15-symbol public C99 ABI header
│   ├── cs_dem_presets.h                   # 5 industrial DEM/robotics presets
│   └── cs_dem_cosim_bridge.h              # ROS 2 / MuJoCo / Unity / ESKF zero-copy bridges
├── bindings/
│   ├── cpp/cs_dem_raii.hpp                # Header-only C++17 RAII 0-Heap wrapper
│   └── python/corescalar_dem.py           # Pure Python ctypes OEM wrapper (4-SO parity)
├── examples/
│   ├── CMakeLists.txt                     # Drop-in CMake template linking evaluation binaries
│   ├── ex01_hopper_discharge.c            # Conical hopper discharge & 6-axis wall load
│   ├── ex02_rotating_drum.c               # 20 RPM rotating drum with 4 OBB lifters
│   └── ex03_gripper_cosim.c               # 100 Hz 2-jaw OBB gripper + Stale-Hold guard
└── docs/
    ├── INTEGRATION_GUIDE_EN.md            # OEM C99 / C++17 / Python / CMake guide (EN)
    ├── INTEGRATION_GUIDE_KO.md            # OEM integration guide (KR)
    ├── EVALUATION_REQUEST_TEMPLATE.md     # Corporate PoC request template
    ├── BENCHMARK_REPORT_EN.md             # Full transparent benchmark report (EN)
    ├── BENCHMARK_REPORT_KO.md             # Full transparent benchmark report (KR)
    ├── benchmarks/                        # Verbatim Colab JSON & CSV benchmark logs
    └── charts/                            # 300 DPI publication charts (fig1–fig4)
```

---

## Requesting an AES-256 Encrypted Evaluation Binary & Commercial Licensing

Prebuilt evaluation libraries (`libcs_dem_cpu.so`, `libcs_dem_lite.so`, `libcs_dem_mt.so`, `libcs_dem_cuda.so`, static `.a`, or cross-compiled Windows/ARM64/RTOS binaries) are issued individually upon request as **serialized, AES-256 encrypted `.7z` / `.zip` archives** with SHA-256 verification checksums and organization-bound `license_blob_t` credentials. See [`SECURITY_AND_EVALUATION.md`](SECURITY_AND_EVALUATION.md) and [`docs/EVALUATION_REQUEST_TEMPLATE.md`](docs/EVALUATION_REQUEST_TEMPLATE.md).

- **Company:** CoreScalar Inc. *(NVIDIA Inception Program Member)*, Sejong-si, Republic of Korea
- **Website:** [https://corescalar.com](https://corescalar.com)
- **Technical Evaluation & Licensing Contact:** **`k.jung@corescalar.com`**
- **ORCID:** [https://orcid.org/0009-0007-7283-2083](https://orcid.org/0009-0007-7283-2083)

---

## License, IP & Legal Notice

- **All Rights Reserved / Proprietary Notice:** All documentation, benchmark reports, charts, and public interface headers in this repository are provided strictly for technical evaluation and integration reference only. Commercial use, redistribution, modification, and creation of derivative works are strictly prohibited without prior written authorization from CoreScalar Inc. No open-source license (MIT, Apache-2.0, BSD, GPL, etc.) is granted.
- **Binary-Only & No Reverse Engineering:** Core engine source code is not disclosed. Software engines are provided solely as target-specific binaries under a separate written agreement. Reverse engineering, decompilation, disassembly, and algorithm extraction are strictly prohibited.
- **Patent Pending Notice:** Technologies and architectures described in this repository are the subject of pending patent applications in the Republic of Korea (Patent Pending).

**Copyright © 2026 CoreScalar Inc. (Jung, Kiman). All Rights Reserved. Patent Pending.**
