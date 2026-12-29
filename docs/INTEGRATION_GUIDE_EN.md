# CoreScalar DEM Engine v1.0.0 — OEM Integration Guide (EN)

This guide explains how to integrate the encrypted evaluation or commercial binary of **CoreScalar DEM Engine (`cs_dem` v1.0.0)** into C99, C++17, Python, CMake, ROS 2, Unity, and MuJoCo host applications.

---

## 1. Public Header Suite (`include/`)

| Header | Role |
| :--- | :--- |
| `include/cs_dem.h` | Frozen 15-symbol public C99 ABI (`CS_DEM_1.0`), structs, enums, status codes, diagnostics. |
| `include/cs_dem_presets.h` | 5 tuned industrial presets (`HOPPER_POWDER`, `ROTATING_DRUM`, `EXCAVATOR_SOIL`, `ROVER_REGOLITH`, `ROBOT_GRIPPER`). |
| `include/cs_dem_cosim_bridge.h` | Header-only zero-copy co-simulation adapters for ROS 2, MuJoCo, Unity, and ESKF + Stale-Hold runaway guard. |

---

## 2. Frozen 15-Symbol C99 ABI Lifecycle

1. **Query & Configure:** Call `cs_dem_default_config()` (or `cs_dem_apply_preset()`), adjust `max_bodies`, `max_boundaries`, `max_pairs`, `d_hat_m`, and `backend`.
2. **Allocate Static Arena (Caller-Owned, 64-Byte Aligned):** Call `cs_dem_workspace_size(&cfg)` and provide a 64-byte aligned static/stack/pool buffer to `cs_dem_init(arena, bytes, &cfg, license_opt, &ctx)`. The engine never calls `malloc` or `free`.
3. **Register Scene:**
   - `cs_dem_set_material_pair(ctx, mat_a, mat_b, &pair)` (up to 16×16 material pairs)
   - `cs_dem_set_field(ctx, &field)` (gravity and optional meshless fluid/vortex field)
   - `cs_dem_set_bodies(ctx, bodies, n_bodies)` (atomic 2-pass validation)
   - `cs_dem_set_boundaries(ctx, boundaries, n_boundaries)` (kinematic position/velocity/omega update per frame)
4. **Step & Read Telemetry:**
   - `cs_dem_step_frame(ctx, &state_soa, dt_frame_s, substeps, wrenches_opt, stats_opt)`
   - `cs_dem_audit_clearance(ctx, &state_soa, &min_body_gap_m, &min_bdry_gap_m)` (independent FP64 geometric clearance check)
   - `cs_dem_get_diagnostics(ctx, &diag)` / `cs_dem_reset(ctx)` (deterministic replay reset)
   - `cs_dem_get_abi_version()` / `cs_dem_status_string(status)` / `cs_dem_default_mat_pair()` / `cs_dem_default_field()`

### Memory Layout (Structure-of-Arrays)
`cs_dem_state_view_t` binds contiguous caller-owned FP64 buffers:
- `pos[3*N]` (world meters), `quat[4*N]` (scalar-first `[w, x, y, z]`), `vel[3*N]` (m/s), `omega[3*N]` (world rad/s), and optional external loads `f_ext[3*N]`, `t_ext[3*N]`.

---

## 3. Linking Prebuilt Evaluation Binaries with CMake

After decrypting your evaluation archive (e.g., into `sdk_lib/`), compile the standalone examples directly:

```bash
cmake -S examples -B build_examples \
  -DCS_DEM_INCLUDE_DIR=$(pwd)/include \
  -DCS_DEM_LIB_PATH=$(pwd)/sdk_lib/libcs_dem_cpu.so
cmake --build build_examples -j
./build_examples/ex01_hopper_discharge
./build_examples/ex02_rotating_drum
./build_examples/ex03_gripper_cosim
```

*(Static archive `.a` linking is equally supported by passing `-DCS_DEM_LIB_PATH=/path/to/libcs_dem_pro.a`.)*

---

## 4. C++17 Zero-Heap RAII Wrapper (`bindings/cpp/cs_dem_raii.hpp`)

```cpp
#include "cs_dem_raii.hpp"

alignas(64) static cs_dem::StaticArena<512 * 1024> g_arena;
static cs_dem::StaticState<64> g_state;

int run_sim() noexcept {
    cs_dem_cfg_t cfg; cs_dem_mat_pair_t mat; cs_dem_field_cfg_t fld;
    cs_dem_apply_preset(CS_DEM_PRESET_ROBOT_GRIPPER, &cfg, &mat, &fld);
    cfg.max_bodies = 64; cfg.max_boundaries = 8; cfg.max_pairs = 4096;

    cs_dem::Engine eng;
    if (eng.init(g_arena, cfg) != CS_DEM_OK) return -1;
    // Register material, field, bodies, boundaries and call eng.step_frame(...)
    return 0;
}
```
Verified with `g++ -std=c++17 -O3 -fno-fast-math -Wall -Wextra -Werror -pedantic` (`operator new = 0`, `operator delete = 0`, bit-exact parity with C99).

---

## 5. Python 3 `ctypes` Binding (`bindings/python/corescalar_dem.py`)

Zero mandatory third-party packages (pure Python 3 standard library; optional zero-copy NumPy views via `st.pos_np()`):

```python
from bindings.python import corescalar_dem as cs

cfg, mat, fld = cs.apply_preset(cs.Preset.HOPPER_POWDER)
cfg.max_bodies, cfg.max_boundaries, cfg.max_pairs = 256, 4, 65536
st = cs.DemState(200)

with cs.DemEngine(cfg=cfg, lib_path="./sdk_lib/libcs_dem_cpu.so") as eng:
    eng.set_material_pair(0, 0, mat)
    eng.set_field(fld)
    # eng.set_bodies(...); eng.set_boundaries(...)
    wrenches, stats = eng.step_frame(st, dt_frame_s=0.01, substeps=5, want_wrenches=True)
    min_body_m, min_wall_m = eng.audit_clearance(st)
```

---

## 6. Co-Simulation Best Practices & Safety Guards

- **Kinematic Velocity Injection:** Always populate both `pos`/`quat` and `vel`/`omega` on moving boundaries (gripper jaws, excavator buckets, rotating drums) so friction transfer matches true boundary kinematics.
- **Stale-Hold Runaway Guard:** For external middleware (ROS 2 / Unity / HIL), pass incoming command freshness `age_ms` through `cs_dem_bridge_apply_stale_guard()` in `include/cs_dem_cosim_bridge.h`. When host telemetry times out, boundary velocity is cleanly clamped to zero (`0.0000 mm` runaway).
- **Recommended Operating Regime:** Optimal for industrial granular media (`e <= 0.5`), dense polydisperse beds, cohesive powders, rotating drums, hoppers, and hard-contact robotic manipulation at macro-timesteps (`dt = 0.5–2.5 ms`).
