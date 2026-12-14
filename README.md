# CoreScalar 6-DOF Physics Engine — Native C++17 SDK & Official Benchmarks (v3.6.3)

**Strict Non-Penetrating (`0.0000 mm`) Polydisperse 6-DOF Rigid-Body Contact & Coulomb Friction Engine**

**CoreScalar 6-DOF** is a compact, standalone **Native C++17 shared library (`55 KB` Commercial Pro / `71 KB` Serialized Evaluation)** exposing a clean **6-symbol C99 ABI** with **zero C++ standard library runtime dependencies** (`libc` and `libm` only; no `libstdc++`, no `libgcc_s`). It is engineered for high-load robotics manipulation, discrete element modeling (DEM), and digital twin simulations requiring strict mathematical non-penetration under high-velocity impacts and high mass/inertia contrasts.

This repository publishes the **public C99 ABI header**, **verified MuJoCo 4.1.0 benchmark datasets**, **Native C++17 Pro-vs-Evaluation audit reports**, and **visualizations**.

> **IP & Evaluation Notice:** CoreScalar 6-DOF is proprietary, patent-pending software developed by **CoreScalar Inc.** This public repository contains **benchmark results, charts, and the public C ABI interface header only** (no engine source code or prebuilt binaries). Qualified engineering teams may request a serialized, AES-256 encrypted evaluation package at **k.jung@corescalar.com**.

---

## Key Highlights

* **Ultra-Compact Native C++17 Binary (`55 KB` Pro / `71 KB` Eval):** Compiled with `-std=c++17 -O3 -fno-fast-math -fno-exceptions -fno-rtti -fvisibility=hidden`. Exports **strictly 6 C99 ABI symbols** with **zero `libstdc++` or `libgcc_s` dependencies** for frictionless deployment on Linux x86_64, containers, and Python (`ctypes`) pipelines.
* **Strict `0.0000 mm` Non-Penetration Across All Substeps:** Verified by an independent exact $O(N^2)$ substep-level clearance audit across all 9 test grids (Stages 1–3, up to **512 spheres / 3,072 DOFs**). Under identical scenes, MuJoCo 4.1.0 penetrates `1.17–3.67 mm` even at `16x` substeps (`1.47–16.27 mm` at `4x` substeps), while CG diverges up to `26,258 mm`.
* **Up to `12.24x` Faster than MuJoCo Newton-16x & `7.86x` Faster than PGS-16x:** On monodisperse high-load compression/shear (Stage 1) and oblique impact (Stage 2), `CoreScalar v3.6.3-Fast` outperforms MuJoCo 16x across all tested grids (`2.67x–7.86x` vs. PGS-16x; `3.46x–12.24x` vs. Newton-16x) and outperforms `MuJoCo PGS-4x` on 5 of 6 grids while maintaining strict zero penetration.
* **Polydisperse Stability Under `10.65x` Mass / `51.54x` Inertia Contrast:** Handles constant-density mixed-radius spheres ($R \in [25, 55]\text{ mm}$) under high-velocity oblique impact with `0.0000 mm` penetration and zero numerical blow-up.
* **Bit-Exact Pro vs. Evaluation Parity & Zero Per-Frame Heap Allocation:** Persistent $O(N)$ internal workspace buffers eliminate per-frame heap allocation; Commercial Pro and Serialized Evaluation builds produce **15/15 bit-exact identical trajectories** across all stages.

![CoreScalar 6-DOF v3.6.3 Overview](docs/charts/overview_512_spheres.png)

---

## Native C++17 Editions & Packaging Architecture

CoreScalar 6-DOF v3.6.3 is built from a unified C++17 codebase into separate **Commercial Pro** and **Serialized Evaluation** shared libraries:

| Edition | Available Presets | Binary Size (Linux x86_64) | Runtime Dependencies | Limits & Delivery |
| :--- | :--- | :---: | :--- | :--- |
| **Commercial Pro** | `Dual`, `Fast`, `Strict` | `55.3 KB` (`55,256 B`) | `libc`, `libm` only | Unlimited time, frames, and bodies; zero license overhead |
| **Serialized Evaluation (PoC)** | `Dual`, `Fast`, `Strict` | `71.8 KB` (`71,800 B`) | `libc`, `libm` only | Configurable time window (default `30 days`), frame quota (default `100,000 frames/process`), and body cap (default `4,096 bodies`); delivered in serialized AES-256 encrypted packages with SHA-256 checksums |

* **`Fast` Preset (Default):** High-throughput configuration delivering `0.0000 mm` penetration with optimal wall-clock performance across all stages.
* **`Strict` Preset:** High-precision rotational dynamics configuration for tight angular-velocity fidelity under severe oblique impacts.
* **`Dual` Build:** Bundles both `Fast` and `Strict` presets selectable at context creation time via `cs6dof_create(CS6DOF_PRESET_FAST | CS6DOF_PRESET_STRICT)`.

---

## Public C99 ABI Integration Overview

The full black-box header is provided in [`include/cs_6dof.h`](include/cs_6dof.h). Only **6 C symbols** are exported by the shared library:

```c
#include "cs_6dof.h"

const char*   cs6dof_version_string(void);
cs6dof_ctx_t* cs6dof_create(int32_t preset);
void          cs6dof_destroy(cs6dof_ctx_t* ctx);
int32_t       cs6dof_get_info(const cs6dof_ctx_t* ctx, cs6dof_engine_info_t* out_info);

/* Polydisperse 6-DOF frame step (per-body radii, masses, and linear/angular damping) */
int32_t cs6dof_step_frame(
    cs6dof_ctx_t* ctx, int32_t n_bodies,
    double* x, double* v, double* omega, const double* f_ext,
    double box_w_x, double box_w_y,
    const double* radii, const double* masses, double mu,
    const double* c_lin, const double* c_ang,
    double dt_frame, int32_t substeps, double margin_dist, int32_t max_passes,
    double* x_substeps_out, cs6dof_step_stats_t* out_stats
);

/* Monodisperse convenience entry point (reuses internal cached property buffers) */
int32_t cs6dof_step_frame_uniform(
    cs6dof_ctx_t* ctx, int32_t n_bodies,
    double* x, double* v, double* omega, const double* f_ext,
    double box_w_x, double box_w_y,
    double radius, double mass, double mu, double c_lin, double c_ang,
    double dt_frame, int32_t substeps, double margin_dist, int32_t max_passes,
    double* x_substeps_out, cs6dof_step_stats_t* out_stats
);
```

Evaluation packages also include a zero-boilerplate Python `ctypes` loader (`python/corescalar_6dof_loader.py`) and the full MuJoCo comparison harness (`public/benchmark_corescalar_vs_mujoco_6dof_v3.py`).

---

## Native C++17 Binary Audit & Pro-vs-Evaluation Verification

Both **Commercial Pro (`libcs_6dof_pro.so`)** and **Serialized Evaluation (`libcs_6dof_eval_*.so`)** builds were audited and cross-checked across all 9 benchmark grids (15 preset/grid combinations + warmup = `277` frames):

* **Numerical Equivalence:** `0.00e+00 mm` `COM_z` and `0.00e+00 rad/s` `RMS |ω|` difference against the reference v3.6.3 implementation across Stages 1–3; **15/15 bit-exact match** between Pro and Evaluation binaries.
* **Substep Penetration Audit:** **`0.0000 mm`** across every substep of all 15 runs.
* **Binary & Symbol Hygiene:** Strictly 6 exported C ABI symbols (`nm -D --defined-only`), zero `libstdc++` / `libgcc_s` links (`ldd`), and verified license enforcement (expiration, clock-rollback guard, frame quota, body cap, preset isolation, and tamper detection).

![Native C++17 Pro vs Eval Parity & Footprint](docs/charts/cpp17_pro_vs_eval_parity.png)

Full verification records are available in [`docs/benchmarks/cpp17_native_audit_v3_6_3.json`](docs/benchmarks/cpp17_native_audit_v3_6_3.json) and [`docs/benchmarks/cpp17_pro_vs_eval_v3_6_3.csv`](docs/benchmarks/cpp17_pro_vs_eval_v3_6_3.csv).

---

## Head-to-Head Benchmark Protocol vs. MuJoCo 4.1.0

| Parameter | Configuration |
| :--- | :--- |
| **Baseline Engine** | MuJoCo `4.1.0` (Native C, `<freejoint/>`, `condim="3"`, `integrator="implicitfast"`, `cone="pyramidal"`, `iterations="100"`, `tolerance="1e-6"`) |
| **MuJoCo Stability Rule** | Stability-compliant `solref` enforcing official bound `timeconst >= 2 * dt_sub` at `1x`, `4x`, and `16x` substeps |
| **CoreScalar Modes** | `v3.6.3-Fast` (default high-throughput preset) and `v3.6.3-Strict` (high-precision rotational preset) |
| **Timing Method** | Median of 3 runs after full warmup; broadphase included inside wall-clock timers |
| **Penetration Audit** | Independent exact $O(N^2)$ clearance check on **every internal substep** (excluded from wall-clock timers) |
| **Scope Disclosure** | Sphere-specialized 6-DOF solver (CoreScalar) vs. general-purpose 6-DOF multibody engine (MuJoCo) |

---

## Stage 1 — Monodisperse 6-DOF Compression + Lateral Shear

* **Setup:** `dt = 2.0 ms`, `mu = 0.5`, 25 frames (`T = 50 ms`), top press `Fz = -220 N` + lateral shear `Fx = +120 N/body`, `R = 40 mm`, `m = 1.0 kg`. CoreScalar (`1x`) vs. MuJoCo (`1x / 4x / 16x`).

| Grid ($N$ / DOFs) | Mode | Median (ms) | ms/Frame | Max Penet. | COM_z | RMS $\|\omega\|$ | vs. PGS-16x | vs. Newton-16x |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **5×5×5** (125 / 750) | MuJoCo PGS (4x) | 78.4 ms | 3.13 ms | 1.5211 mm | 177.15 mm | 28.50 r/s | — | — |
| | MuJoCo Newton (16x) | 240.4 ms | 9.61 ms | 1.7381 mm | 176.42 mm | 29.58 r/s | — | 1.00x |
| | MuJoCo PGS (16x) | 546.8 ms | 21.87 ms | 1.7382 mm | 176.42 mm | 29.57 r/s | 1.00x | — |
| | CoreScalar Strict (1x) | 123.0 ms | 4.92 ms | **0.0000 mm** | 182.45 mm | 23.04 r/s | 2.95x | 1.91x |
| | **CoreScalar Fast (1x)** | **69.6 ms** | **2.78 ms** | **0.0000 mm** | 184.82 mm | 20.84 r/s | **7.86x** | **3.46x** |
| **6×6×6** (216 / 1,296) | MuJoCo PGS (4x) | 109.7 ms | 4.39 ms | 1.5197 mm | 223.02 mm | 28.43 r/s | — | — |
| | MuJoCo Newton (16x) | 350.1 ms | 14.00 ms | 1.2069 mm | 222.45 mm | 27.14 r/s | — | 1.00x |
| | MuJoCo PGS (16x) | 529.1 ms | 21.16 ms | 1.2069 mm | 222.45 mm | 27.07 r/s | 1.00x | — |
| | CoreScalar Strict (1x) | 149.4 ms | 5.98 ms | **0.0000 mm** | 227.73 mm | 22.22 r/s | 3.55x | 2.52x |
| | **CoreScalar Fast (1x)** | **67.3 ms** | **2.69 ms** | **0.0000 mm** | 229.04 mm | 18.51 r/s | **7.86x** | **5.20x** |
| **8×8×8** (512 / 3,072) | MuJoCo PGS (4x) | 322.1 ms | 12.89 ms | 1.4670 mm | 305.44 mm | 23.79 r/s | — | — |
| | MuJoCo Newton (16x) | 1,130.8 ms | 45.23 ms | 1.2114 mm | 305.22 mm | 23.04 r/s | — | 1.00x |
| | MuJoCo PGS (16x) | 1,017.6 ms | 40.70 ms | 1.1721 mm | 305.22 mm | 23.03 r/s | 1.00x | — |
| | CoreScalar Strict (1x) | 351.2 ms | 14.05 ms | **0.0000 mm** | 308.37 mm | 23.23 r/s | 2.91x | 3.54x |
| | **CoreScalar Fast (1x)** | **183.3 ms** | **7.33 ms** | **0.0000 mm** | 309.00 mm | 21.17 r/s | **5.55x** | **6.17x** |

*Note: Speedup ratios for `Strict` and `Fast` are computed against their respective paired MuJoCo runs (full paired numbers in `docs/benchmarks/results_v3_6_3.json`).*

![Stage 1 Benchmark](docs/charts/stage1_compression_shear.png)

---

## Stage 2 — Monodisperse 6-DOF High-Velocity Oblique Impact + Stick-Slip Friction

* **Setup:** `dt = 8.0 ms`, `vz = -2.5 m/s`, `vx = +1.0 m/s`, `mu = 0.5`, 15 frames, `R = 40 mm`, `m = 1.0 kg`. CoreScalar (`4x`) vs. MuJoCo (`1x / 4x / 16x`).

| Grid ($N$ / DOFs) | Mode | Median (ms) | ms/Frame | Max Penet. | COM_z | RMS $\|\omega\|$ | vs. PGS-16x | vs. Newton-16x |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **5×5×5** (125 / 750) | MuJoCo PGS (4x) | 269.4 ms | 17.96 ms | 6.1581 mm | 151.80 mm | 11.16 r/s | — | — |
| | MuJoCo Newton (16x) | 573.0 ms | 38.20 ms | 1.8177 mm | 155.58 mm | 8.25 r/s | — | 1.00x |
| | MuJoCo PGS (16x) | 491.7 ms | 32.78 ms | 1.8176 mm | 156.01 mm | 8.19 r/s | 1.00x | — |
| | CoreScalar Strict (4x) | 223.1 ms | 14.87 ms | **0.0000 mm** | 170.32 mm | 9.24 r/s | 2.19x | 3.54x |
| | **CoreScalar Fast (4x)** | **112.0 ms** | **7.47 ms** | **0.0000 mm** | 170.50 mm | 15.64 r/s | **4.39x** | **5.12x** |
| **6×6×6** (216 / 1,296) | MuJoCo PGS (4x) | 425.6 ms | 28.37 ms | 6.0886 mm | 185.87 mm | 6.28 r/s | — | — |
| | MuJoCo Newton (16x) | 1,363.5 ms | 90.90 ms | 1.5925 mm | 187.66 mm | 4.91 r/s | — | 1.00x |
| | MuJoCo PGS (16x) | 848.2 ms | 56.54 ms | 1.5924 mm | 187.85 mm | 6.22 r/s | 1.00x | — |
| | CoreScalar Strict (4x) | 505.9 ms | 33.73 ms | **0.0000 mm** | 193.08 mm | 4.74 r/s | 1.68x | 2.70x |
| | **CoreScalar Fast (4x)** | **270.1 ms** | **18.01 ms** | **0.0000 mm** | 192.13 mm | 6.94 r/s | **3.14x** | **5.05x** |
| **8×8×8** (512 / 3,072) | MuJoCo Newton (4x) | 12,072.3 ms | 804.82 ms | 7.0690 mm | 252.89 mm | 8.25 r/s | — | — |
| | MuJoCo CG (16x) | 747.7 ms | 49.84 ms | 26,257.99 mm | 2,093.32 mm | 1,699.37 r/s | Diverged | Diverged |
| | MuJoCo Newton (16x) | 10,523.0 ms | 701.53 ms | 1.6359 mm | 252.28 mm | 6.37 r/s | — | 1.00x |
| | MuJoCo PGS (16x) | 2,299.2 ms | 153.28 ms | 1.6374 mm | 252.43 mm | 6.48 r/s | 1.00x | — |
| | CoreScalar Strict (4x) | 1,680.4 ms | 112.03 ms | **0.0000 mm** | 265.21 mm | 8.03 r/s | 1.54x | 6.29x |
| | **CoreScalar Fast (4x)** | **859.8 ms** | **57.32 ms** | **0.0000 mm** | 265.28 mm | 10.23 r/s | **2.67x** | **12.24x** |

![Stage 2 Benchmark](docs/charts/stage2_oblique_impact.png)

---

## Stage 3 — Polydisperse 6-DOF Oblique Impact + Compression + Shear

* **Setup:** Dense gravity-settled polydisperse packing with constant material density: $R \in [25, 55]\text{ mm}$ (`2.20x` radius ratio, `10.65x` mass ratio, `51.54x` inertia ratio), `vz = -2.0 m/s`, `vx = +0.8 m/s`, `dt = 8.0 ms`, `mu = 0.5`, 15 frames.

| Grid ($N$ / DOFs) | Mode | Median (ms) | ms/Frame | Max Penet. | COM_z | RMS $\|\omega\|$ | Status |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **5×5×5** (125 / 750) | MuJoCo PGS (4x) | 119.4 ms | 7.96 ms | 12.6386 mm | 146.18 mm | 24.68 r/s | PENETRATED (>50% of $R_{\min}$) |
| | MuJoCo Newton (16x) | 189.0 ms | 12.60 ms | 2.2087 mm | 147.60 mm | 16.79 r/s | PENETRATED |
| | MuJoCo PGS (16x) | 466.2 ms | 31.08 ms | 2.0345 mm | 146.30 mm | 18.76 r/s | PENETRATED |
| | CoreScalar Strict (4x) | 555.2 ms | 37.01 ms | **0.0000 mm** | 154.00 mm | 16.26 r/s | **0-PEN PASS** |
| | **CoreScalar Fast (4x)** | **477.1 ms** | **31.81 ms** | **0.0000 mm** | 153.53 mm | 18.71 r/s | **0-PEN PASS (0.98x PGS-16x)** |
| **6×6×6** (216 / 1,296) | MuJoCo PGS (4x) | 195.0 ms | 13.00 ms | 16.2682 mm | 169.13 mm | 24.39 r/s | PENETRATED (>65% of $R_{\min}$) |
| | MuJoCo Newton (16x) | 276.2 ms | 18.41 ms | 3.6659 mm | 166.72 mm | 25.58 r/s | PENETRATED |
| | MuJoCo PGS (16x) | 449.1 ms | 29.94 ms | 3.6665 mm | 169.41 mm | 22.43 r/s | PENETRATED |
| | CoreScalar Strict (4x) | 1,128.2 ms | 75.22 ms | **0.0000 mm** | 179.82 mm | 22.31 r/s | **0-PEN PASS** |
| | **CoreScalar Fast (4x)** | **711.5 ms** | **47.43 ms** | **0.0000 mm** | 181.79 mm | 22.62 r/s | **0-PEN PASS** |
| **8×8×8** (512 / 3,072) | MuJoCo CG (4x) | 518.4 ms | 34.56 ms | 7,454.12 mm | 650.21 mm | 597.01 r/s | DIVERGED |
| | MuJoCo PGS (4x) | 509.0 ms | 33.93 ms | 13.3937 mm | 227.83 mm | 35.12 r/s | PENETRATED (>53% of $R_{\min}$) |
| | MuJoCo Newton (16x) | 770.7 ms | 51.38 ms | 3.6298 mm | 227.57 mm | 33.00 r/s | PENETRATED |
| | MuJoCo PGS (16x) | 1,325.1 ms | 88.34 ms | 3.0375 mm | 228.15 mm | 30.76 r/s | PENETRATED |
| | CoreScalar Strict (4x) | 2,699.9 ms | 180.00 ms | **0.0000 mm** | 243.05 mm | 27.90 r/s | **0-PEN PASS** |
| | **CoreScalar Fast (4x)** | **2,521.7 ms** | **168.12 ms** | **0.0000 mm** | 243.69 mm | 27.32 r/s | **0-PEN PASS** |

![Stage 3 Benchmark](docs/charts/stage3_polydisperse_safety.png)

---

## Repository Contents

```text
.
├── README.md
├── LICENSE
├── include/
│   └── cs_6dof.h                                  # Public C99 ABI interface header
└── docs/
    ├── benchmarks/
    │   ├── results_v3_6_3.json                    # Full paired MuJoCo 4.1.0 vs. CoreScalar dataset
    │   ├── summary_v3_6_3.csv                     # Flat spreadsheet summary
    │   ├── cpp17_native_audit_v3_6_3.json         # Native C++17 binary audit & Pro-vs-Eval parity
    │   └── cpp17_pro_vs_eval_v3_6_3.csv           # Pro vs. Eval runtime & bit-exactness table
    └── charts/
        ├── overview_512_spheres.png               # Speedup & 512-sphere penetration overview
        ├── stage1_compression_shear.png           # Stage 1 execution time & penetration audit
        ├── stage2_oblique_impact.png              # Stage 2 oblique impact time & penetration audit
        ├── stage3_polydisperse_safety.png         # Stage 3 polydisperse stability & penetration audit
        └── cpp17_pro_vs_eval_parity.png           # Native C++17 Pro vs. Eval parity & binary footprint
```

---

## Requesting a Serialized Evaluation Package (PoC)

Prebuilt, serialized, AES-256 encrypted **Native C++17 Evaluation SDK** packages (including the C99 header, stripped `.so` library, SHA-256 integrity checksum, Python `ctypes` loader, and MuJoCo benchmark harness) are available upon request for robotics, DEM, and physics simulation teams.

* **Email:** `k.jung@corescalar.com`
* **Website:** `https://corescalar.com`
* **Information to include:** Organization name, target platform (`Linux x86_64`, custom builds for `Linux ARM64` / `Windows x64` upon request), preferred preset (`Dual`, `Fast`, or `Strict`), and evaluation use case.

---

*Copyright (c) 2026 CoreScalar Inc. All rights reserved. Patent pending.*
