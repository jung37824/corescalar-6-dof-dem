# CoreScalar DEM Engine (`cs_dem` v1.0.0) — Verified Multi-Engine Benchmark Report

- **Date:** 2026-12-24 (KST)
- **Testbed:** Google Colab Linux x86_64 (`2 vCPU`, `12.67 GB RAM`, `GCC 13.3.0`, CPU-only)
- **Evaluated Engine:** `CoreScalar DEM v1.0.0` (`-std=c99 -O3 -fno-fast-math -Wall -Wextra -Werror -pedantic -Wstack-usage=1024`, `0 B` runtime heap, `0 B` `.data/.bss`, 15 exported ABI symbols, Full RELRO + BIND_NOW)
- **Competitor Engines:**
  - **MuJoCo 4.2.0** (`Newton`, `CG`, `PGS` solvers, `Euler` integrator, elliptic friction cone)
  - **LAMMPS GRANULAR** (`7 Feb 2024 - Update 1`, `/usr/bin/lmp`, `pair_style gran/hooke/history`)
- **Independent Audit:** Every trajectory across all engines was scored identically by an engine-agnostic FP64 geometric auditor (`external_fp64_auditor.py`, 6/6 unit tests PASS).

---

## 1. Executive Comparison Matrix (Strengths & Transparent Trade-Offs)

| Metric / Benchmark | CoreScalar DEM v1.0.0 | MuJoCo 4.2.0 | LAMMPS GRANULAR | Objective Assessment |
| :--- | :---: | :---: | :---: | :--- |
| **Non-Penetration Across All 6 Suites** | **`0.00 um`** (100% of runs) | `26 – 19,478 um` (+ NaN) | `49 – 2,307 um` (+ Diverged) | Only engine maintaining strict `0.0000 mm` separation across all shapes, speeds, and scales. |
| **High-Speed 3-Shape Impact (`-20 m/s`, `N=48`)** | **`0.00 um`**, 0 div (`1.46 s`) | `2 ms`: **3/3 NaN**; `0.5 ms`: `2,446–19,478 um` / PGS NaN | N/A *(spheres only)* | Unconditional non-penetrating stability at `dt = 2 ms` macro-timesteps. |
| **100:1 Mass / 4:1 Radius Stack (`N=18`, `42.365 N`)** | **`0.00 um`**, **`0.000%`** load err (`0.44 s`) | `99.4 um`, `0.81–2.71%` err (`0.05 s`) | `0.1 ms`: `392 um`, `0.000%` (`0.45 s`); `2 ms`: **Diverged** | Exact static equilibrium with zero penetration at `dt = 2 ms`. |
| **Scale Throughput (`N=1,024 / 4,096`, `2.5 ms`)** | **`2.74 s / 16.11 s`** (`0.00 um`) | `45.50 s` / **TIMEOUT (>180 s)** (`7,287 um`) | `0.2 ms`: **`0.56 s / 1.12 s`** (`911–2,307 um`); `2.5 ms`: **Diverged** | **16.6× faster than MuJoCo at `N=1,024`**; LAMMPS is faster on soft spheres at small explicit `dt` with up to 23% radius overlap. |
| **Memory & Binary Footprint (`N=1,024`)** | Arena **`1.43 MB`** (`0 B` heap), RSS `33.4 MB`, **`.so = 100 KB`** | RSS **`207.0 MB`**, pip pkg **`51.5 MB`** | RSS `49.3 MB` (`liblammps.so` dynamic) | **6.2× lower RSS** and **526× smaller deployable binary** than MuJoCo. |
| **Bitwise Determinism (`SHA-256`, `N=128`)** | **PASS** (`0xAA==0x55`, `MT T1==T2`, `CUDA_EMU`) | PASS (`1T Run1==Run2`) | PASS (`1T Run1==Run2`) | Bit-exact invariance across dirty arena scrubs and thread counts. |
| **High-Restitution Elastic Bounce (`e=0.90`, `kn=1000`)** | `v_z` damped (`+0.30` vs `+1.27 m/s`) | Accurate (`+1.275 m/s`, `684 um` pen) | Accurate (`+1.272 m/s`, `684 um` pen) | **Known trade-off:** Implicit hard-contact integration exhibits higher normal rebound damping on very elastic (`e ≥ 0.90`) soft-spring bounces. |

---

## 2. Public & Real-Material Dataset Results

### 2.1 DS-3 (Zenodo 19691595, MFiX-DEM 6-DOF Reference) — Oblique Collisions
*Reference: Sharma & Fink (2025), MFiX-DEM (`dt_internal = 1e-7 s`, `R = 2.5 mm`, `rho = 4000 kg/m³`, `kn = 1000 N/m`, `mu = 0.1`, `e = 0.9`).*

| Case | Engine | Mode (`dt_sub`) | Pos RMSE (mm) | Final `v` Err (%) | Final `ω` Err (%) | Max Pen (um) | Wall (ms) | Diverged |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `2Spheres` | MFiX-DEM Ref | `1.0e-7 s` | `0.0000` | `0.00` | `0.00` | `486.89` | N/A | False |
| `2Spheres` | **CoreScalar DEM** | `1.0e-4 s` / `1.0e-5 s` | `1.3458` / `0.9748` | `27.05` / `21.42` | `35.26` / `38.12` | **`0.00` / `0.00`** | `39.96` / `75.06` | False |
| `2Spheres` | MuJoCo Newton | `1.0e-4 s` / `1.0e-5 s` | `0.3692` / `0.3726` | `6.20` / `6.26` | `86.17` / `86.47` | `486.07` / `487.68` | `33.44` / `39.14` | False |
| `2Spheres` | LAMMPS Gran | `1.0e-5 s` / `1.0e-4 s` | `0.0232` / `0.0267` | `0.18` / `0.27` | `8.70` / `8.80` | `488.58` / `487.00` | `2200.1` / `449.6` | False |
| `1Sphere_Wall` | MFiX-DEM Ref | `1.0e-7 s` | `0.0000` | `0.00` | `0.00` | `682.70` | N/A | False |
| `1Sphere_Wall` | **CoreScalar DEM** | `1.0e-4 s` / `1.0e-5 s` | `9.7647` / `8.2385` | `66.13` / `57.28` | **`26.12` / `20.24`** | **`0.00` / `0.00`** | `3.64` / `9.67` | False |
| `1Sphere_Wall` | MuJoCo Newton | `1.0e-4 s` / `1.0e-5 s` | `1.7447` / `1.7477` | `10.86` / `10.88` | `64.21` / `64.36` | `680.26` / `683.84` | `4.16` / `10.05` | False |
| `1Sphere_Wall` | LAMMPS Gran | `1.0e-5 s` / `1.0e-4 s` | `1.4379` / `1.4271` | `8.96` / `8.90` | `45.18` / `44.67` | `684.05` / `680.55` | `1546.4` / `528.8` | False |

### 2.2 DS-3 60-Sphere Gravity Enclosure — 1,500 Frames (`-Y` Gravity Verified)
*`N = 60`, `30×30×30 mm` closed box, `g = (0, -9.81, 0) m/s²`, `mu_pp = 0.1`, `mu_pw = 0.3`, `W = 0.1541 N`.*

| Engine | Mode (`dt_sub`) | Pos RMSE (mm) | Final `CoM_Y` (mm) | Max Pen (um) | Floor `Fn` (N) | Load Eq Err (%) | Median Wall (s) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| MFiX-DEM Ref | `1.0e-7 s` | `0.000` | `5.067` | `57.00` | N/A | N/A | N/A |
| **CoreScalar DEM** | `1.0e-4 s` | **`3.039`** | `4.712` | **`0.00`** | `0.1560` | **`1.25%`** | `4.065` |
| **CoreScalar DEM** | `2.5e-5 s` | **`2.932`** | `4.574` | **`0.00`** | `0.1629` | `5.71%` | `9.078` |
| MuJoCo Newton | `1.0e-4 s` | `3.929` | `6.611` | `78.28` | `0.1640` | `6.45%` | `0.145` |
| MuJoCo Newton | `2.5e-5 s` | `3.551` | `6.268` | `62.99` | `0.1862` | `20.84%` | `0.723` |
| MuJoCo CG | `1.0e-4 s` | `3.920` | `6.464` | `82.70` | `0.1465` | `4.92%` | `0.144` |
| LAMMPS Gran | `2.5e-5 s` | `2.628` | `5.196` | `60.48` | `0.1573` | `2.10%` | `0.433` |
| LAMMPS Gran | `1.0e-4 s` | `2.866` | `5.358` | `56.75` | `0.1389` | `9.85%` | `0.468` |

### 2.3 DS-2 (PMC9837167 PLA Properties) Conical Hopper Discharge — `N = 200`, `1.0 s`
*`d_p = 5.95 mm`, `m = 0.25 g`, `mu_pp = 0.47`, `mu_pw = 0.49`, orifice `D0 = 32.5 mm`, silo `D = 150 mm`.*

| Engine | Mode (`dt_sub`) | Cone Geometry | Discharged | Active `MDR_20_80` (kg/s) | Body Pen (um) | Wall Pen (um) | Wall (s) | Diverged |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **CoreScalar DEM** | `1.0e-3 s` | Analytical hollow cone | `200/200` | `0.2308` | **`0.00`** | **`0.00`** | `30.148` | False |
| **CoreScalar DEM** | `2.0e-3 s` | Analytical hollow cone | `200/200` | `0.2308` | **`0.00`** | **`0.00`** | `18.927` | False |
| MuJoCo Newton | `2.0e-4 s` | 24-facet tangent cone | `200/200` | `0.2727` | `575.36` | `306.69` | `4.404` | False |
| MuJoCo Newton | `1.0e-3 s` | 24-facet tangent cone | `200/200` | `0.2727` | `614.77` | `745.34` | `1.185` | False |
| LAMMPS Gran | `5.0e-5 s` | Region union cone+bin | `0/200` | `0.0000` | FAIL | FAIL | `2.311` | **True** |
| LAMMPS Gran | `1.0e-3 s` | Region union cone+bin | `0/200` | `0.0000` | FAIL | FAIL | `0.607` | **True** |

---

## 3. Hard-Contact Stress Benchmarks (S1 / S2 / S3)

- **S1 High-Speed 3-Shape Drop (`N=48`: 16 Spheres + 16 Capsules + 16 2-Sphere Clumps):**
  - `v0 = -4 m/s`: CoreScalar maintains `0.00 um` at `2 ms` (`2.11 s`) and `1 ms` (`1.46 s`), vs. MuJoCo `3,327–3,333 um` (`2 ms`) and `1,452–1,453 um` (`0.5 ms`).
  - `v0 = -20 m/s`: CoreScalar maintains **`0.00 um`** (`1.46 s` @ `2 ms`, `0` divergences). MuJoCo **diverges (NaN) across Newton/CG/PGS at `2 ms`**; at `0.5 ms`, Newton penetrates `2,446 um`, CG penetrates `19,478 um`, and PGS diverges to NaN.
- **S2 Polydisperse 100:1 Mass Ratio & 4:1 Radius Ratio Stack (`N=18`, `42.365 N`):**
  - CoreScalar (`2 ms`): **`0.00 um`**, `Fz = 42.3647 N` (**`0.000%` error**, `0.441 s`).
  - MuJoCo (`2 ms / 0.5 ms`): `99.4 um` (`0.81–2.71%` err) / `26.5 um` (`0.11–0.77%` err).
  - LAMMPS (`0.1 ms`): `392.3 um`, `0.000%` err (`0.450 s`); at `2 ms`: **Diverged**.
- **S3 2-Jaw Parallel OBB Gripper (`100 Hz`):**
  - CoreScalar (`2 ms`): Lifted object to **`57.56 mm`** (`0.00 um`, **`0.149 ms/frame`** — 67× faster than 100 Hz real-time budget).
  - MuJoCo (`Newton / CG / PGS`, `mocap` jaws, `2 ms`): Even with matched `0.8 mm` margin (`189 um` pen) and `0.4 mm` squeeze (`200 um` pen), kinematic mocap position stepping slipped (`15.00 mm`).

---

## 4. Scalability (`N = 256` to `4,096`), Memory Footprint & Determinism

| `N` | Engine | `dt_sub` | Wall (s) | Throughput (`kBody·sub/s`) | Max Pen (um) | Subprocess Peak RSS (MB) | Static Arena (MB) |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **256** | CoreScalar CPU_C99 / MT(2T) | `2.5 ms` | `0.632` / `0.612` | `16.2` / `16.7` | **`0.00`** | `31.85` / `31.75` | `0.43` |
| **256** | CoreScalar CUDA_EMU (FP32) | `2.5 ms` | `0.686` | `14.9` | **`0.00`** | `32.00` | `0.46` |
| **256** | MuJoCo Newton | `2.5 ms` | `0.663` | `15.4` | `5,140.5` | `71.20` | Dynamic |
| **256** | LAMMPS Granular | `0.2 ms` / `2.5 ms` | `0.442` / **DIV** | `289.8` / `0.0` | `514.1` / **DIV** | `48.07` | Dynamic |
| **1,024** | **CoreScalar CPU_C99** | `2.5 ms` | **`2.742`** | **`14.9`** | **`0.00`** | **`33.41`** | **`1.43`** |
| **1,024** | CoreScalar CPU_MT (2T) | `2.5 ms` | `5.121` | `8.0` | **`0.00`** | `33.57` | `1.45` |
| **1,024** | CoreScalar CUDA_EMU (FP32) | `2.5 ms` | `4.177` | `9.8` | **`0.00`** | `33.48` | `1.54` |
| **1,024** | MuJoCo Newton | `2.5 ms` | `45.499` | `0.9` | `7,287.3` | `207.01` | Dynamic |
| **1,024** | LAMMPS Granular | `0.2 ms` / `2.5 ms` | `0.562` / **DIV** | `910.4` / `0.0` | `911.1` / **DIV** | `49.32` | Dynamic |
| **4,096** | **CoreScalar CPU_C99** | `2.5 ms` | **`16.111`** | **`10.2`** | **`0.00`** | **`40.70`** | **`5.69`** |
| **4,096** | CoreScalar CPU_MT (2T) | `2.5 ms` | `16.644` | `9.8` | **`0.00`** | `40.95` | `5.75` |
| **4,096** | CoreScalar CUDA_EMU (FP32) | `2.5 ms` | `20.238` | `8.1` | **`0.00`** | `41.45` | `6.10` |
| **4,096** | MuJoCo Newton | `2.5 ms` | **TIMEOUT (>180 s)** | `0.0` | FAIL | FAIL | Dynamic |
| **4,096** | LAMMPS Granular | `0.2 ms` / `2.5 ms` | `1.115` / **DIV** | `1,837.0` / `0.0` | `2,306.6` / **DIV** | `51.92` | Dynamic |

- **Binary Footprint:** `libcs_dem_cpu.so = 102,600 B (0.098 MB)`, `libcs_dem_lite.so = 102,600 B`, `libcs_dem_mt.so = 115,264 B`, `libcs_dem_cuda_emu.so = 156,568 B` vs. MuJoCo pip package `54,004,227 B (51.50 MB)`.
- **Multi-Thread Note:** On Colab's shared 2-vCPU virtual machine, `CPU_MT (T=2)` experienced synchronization contention at `N = 1,024` (`5.12 s` vs. `2.74 s` 1T); dedicated `>= 4`-core hosts or Native NVIDIA CUDA are recommended for parallel acceleration.
- **Bitwise Determinism (`N=128`, 20 frames):** `5/5` SHA-256 checks PASS (`CPU_C99 0xAA==0x55`: `cecf0ec6ceb53189`; `CPU_MT T1==T2`: `6ec478b6ceef5bc6`; `CUDA_EMU 0xAA==0x55`: `ec60c61e22bf5b4e`).
