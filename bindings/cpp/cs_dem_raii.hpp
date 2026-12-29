/* =========================================================================
 * bindings/cpp/cs_dem_raii.hpp
 * CoreScalar DEM Engine (cs_dem v1.0.0) — Header-Only C++17 RAII 0-Heap Wrapper
 * Zero Dynamic Heap (0 new/delete) | Exception-Free (noexcept) | 64 B Aligned
 * Wraps all 15 C99 ABI functions + Appendix A Presets + Co-Sim Bridges
 * ========================================================================= */
#ifndef CS_DEM_RAII_HPP
#define CS_DEM_RAII_HPP

#include "cs_dem.h"
#include "cs_dem_presets.h"
#include "cs_dem_cosim_bridge.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace corescalar {
namespace dem {

/* ========================================================================= */
/* 1. 64-Byte Aligned Caller-Owned Static Arena (Zero Heap)                  */
/* ========================================================================= */
template <std::size_t Bytes>
struct alignas(CS_DEM_WORKSPACE_ALIGN) StaticArena {
    static_assert(Bytes >= CS_DEM_WORKSPACE_ALIGN, "Arena must be at least 64 bytes.");
    std::array<unsigned char, Bytes> storage{};

    void *data() noexcept { return static_cast<void *>(storage.data()); }
    const void *data() const noexcept { return static_cast<const void *>(storage.data()); }
    static constexpr std::size_t size() noexcept { return Bytes; }

    void scrub(unsigned char pattern) noexcept {
        std::memset(storage.data(), static_cast<int>(pattern), Bytes);
    }
};

/* ========================================================================= */
/* 2. Zero-Heap Structure-of-Arrays (SoA) State Container                    */
/* ========================================================================= */
template <std::size_t MaxBodies>
struct StaticState {
    static_assert(MaxBodies >= 1u, "MaxBodies must be >= 1.");
    std::array<double, MaxBodies * 3u> pos{};
    std::array<double, MaxBodies * 4u> quat{};
    std::array<double, MaxBodies * 3u> vel{};
    std::array<double, MaxBodies * 3u> omega{};

    void clear_identity() noexcept {
        pos.fill(0.0);
        quat.fill(0.0);
        vel.fill(0.0);
        omega.fill(0.0);
        for (std::size_t i = 0u; i < MaxBodies; ++i) {
            quat[i * 4u + 0u] = 1.0;
        }
    }

    cs_dem_state_view_t view(
        const double *f_ext_opt = nullptr,
        const double *t_ext_opt = nullptr
    ) noexcept {
        cs_dem_state_view_t v{};
        v.pos       = pos.data();
        v.quat      = quat.data();
        v.vel       = vel.data();
        v.omega     = omega.data();
        v.f_ext_opt = f_ext_opt;
        v.t_ext_opt = t_ext_opt;
        return v;
    }

    void set_pos(std::size_t i, double x, double y, double z) noexcept {
        pos[i * 3u + 0u] = x;
        pos[i * 3u + 1u] = y;
        pos[i * 3u + 2u] = z;
    }

    void set_quat(std::size_t i, double w, double x, double y, double z) noexcept {
        quat[i * 4u + 0u] = w;
        quat[i * 4u + 1u] = x;
        quat[i * 4u + 2u] = y;
        quat[i * 4u + 3u] = z;
    }

    void set_vel(std::size_t i, double vx, double vy, double vz) noexcept {
        vel[i * 3u + 0u] = vx;
        vel[i * 3u + 1u] = vy;
        vel[i * 3u + 2u] = vz;
    }

    void set_omega(std::size_t i, double wx, double wy, double wz) noexcept {
        omega[i * 3u + 0u] = wx;
        omega[i * 3u + 1u] = wy;
        omega[i * 3u + 2u] = wz;
    }
};

struct ClearanceAudit {
    double min_body_gap_m{0.0};
    double min_bdry_gap_m{0.0};

    double min_overall_m() const noexcept {
        return (min_body_gap_m < min_bdry_gap_m) ? min_body_gap_m : min_bdry_gap_m;
    }

    bool non_penetrating() const noexcept {
        return (min_body_gap_m >= 0.0) && (min_bdry_gap_m >= 0.0);
    }
};

/* ========================================================================= */
/* 3. Shape & Boundary Descriptor Convenience Builders (0-Heap, noexcept)    */
/* ========================================================================= */
inline cs_dem_body_desc_t make_sphere(
    double mass_kg,
    double radius_m,
    uint32_t material_id = 0u,
    double c_lin = 0.02,
    double c_ang = 1.0e-5
) noexcept {
    cs_dem_body_desc_t b{};
    const double j = 0.4 * mass_kg * radius_m * radius_m;
    b.shape_type      = static_cast<uint32_t>(CS_DEM_SHAPE_SPHERE);
    b.material_id     = material_id;
    b.num_sub_spheres = 1u;
    b.mass_kg         = mass_kg;
    b.inertia_body[0] = j;
    b.inertia_body[1] = j;
    b.inertia_body[2] = j;
    b.radius_m        = radius_m;
    b.c_lin           = c_lin;
    b.c_ang           = c_ang;
    return b;
}

inline cs_dem_body_desc_t make_capsule(
    double mass_kg,
    double radius_m,
    double half_len_m,
    double j_xy,
    double j_z,
    uint32_t material_id = 0u,
    double c_lin = 0.02,
    double c_ang = 1.0e-5
) noexcept {
    cs_dem_body_desc_t b{};
    b.shape_type      = static_cast<uint32_t>(CS_DEM_SHAPE_CAPSULE);
    b.material_id     = material_id;
    b.num_sub_spheres = 1u;
    b.mass_kg         = mass_kg;
    b.inertia_body[0] = j_xy;
    b.inertia_body[1] = j_xy;
    b.inertia_body[2] = j_z;
    b.radius_m        = radius_m;
    b.half_len_m      = half_len_m;
    b.c_lin           = c_lin;
    b.c_ang           = c_ang;
    return b;
}

inline cs_dem_body_desc_t make_clump2(
    double mass_kg,
    double half_sep_x,
    double sub_radius_m,
    double j_x,
    double j_yz,
    uint32_t material_id = 0u,
    double c_lin = 0.02,
    double c_ang = 1.0e-5
) noexcept {
    cs_dem_body_desc_t b{};
    b.shape_type         = static_cast<uint32_t>(CS_DEM_SHAPE_CLUMP);
    b.material_id        = material_id;
    b.num_sub_spheres    = 2u;
    b.mass_kg            = mass_kg;
    b.inertia_body[0]    = j_x;
    b.inertia_body[1]    = j_yz;
    b.inertia_body[2]    = j_yz;
    b.sub_offset_b[0][0] = -half_sep_x;
    b.sub_radius_m[0]    = sub_radius_m;
    b.sub_offset_b[1][0] =  half_sep_x;
    b.sub_radius_m[1]    = sub_radius_m;
    b.c_lin              = c_lin;
    b.c_ang              = c_ang;
    return b;
}

inline cs_dem_boundary_t make_plane(
    double px = 0.0, double py = 0.0, double pz = 0.0,
    double qw = 1.0, double qx = 0.0, double qy = 0.0, double qz = 0.0,
    uint32_t material_id = 0u
) noexcept {
    cs_dem_boundary_t bd{};
    bd.bdry_type   = static_cast<uint32_t>(CS_DEM_BDRY_PLANE);
    bd.material_id = material_id;
    bd.valid       = 1u;
    bd.pos[0] = px; bd.pos[1] = py; bd.pos[2] = pz;
    bd.quat[0] = qw; bd.quat[1] = qx; bd.quat[2] = qy; bd.quat[3] = qz;
    return bd;
}

inline cs_dem_boundary_t make_obb(
    double hx, double hy, double hz,
    double px = 0.0, double py = 0.0, double pz = 0.0,
    uint32_t material_id = 0u
) noexcept {
    cs_dem_boundary_t bd{};
    bd.bdry_type   = static_cast<uint32_t>(CS_DEM_BDRY_OBB);
    bd.material_id = material_id;
    bd.valid       = 1u;
    bd.pos[0] = px; bd.pos[1] = py; bd.pos[2] = pz;
    bd.quat[0] = 1.0;
    bd.extents[0] = hx; bd.extents[1] = hy; bd.extents[2] = hz;
    return bd;
}

/* ========================================================================= */
/* 4. Header-Only Co-Simulation Bridge Wrappers                              */
/* ========================================================================= */
namespace bridge {

inline void sanitize_quat(const double q_in[4], double q_out[4]) noexcept {
    cs_dem_bridge_sanitize_quat(q_in, q_out);
}

inline uint32_t apply_stale_guard(cs_dem_boundary_t &bdry) noexcept {
    return cs_dem_bridge_apply_stale_guard(&bdry);
}

inline uint32_t update_pose_wxyz(
    cs_dem_boundary_t &bdry,
    const double pos_w[3],
    const double quat_wxyz[4],
    const double vel_w[3],
    const double omega_w[3],
    uint32_t age_ms = 0u,
    uint32_t valid = 1u
) noexcept {
    return cs_dem_bridge_update_pose_wxyz(&bdry, pos_w, quat_wxyz, vel_w, omega_w, age_ms, valid);
}

inline uint32_t from_ros2_pose(
    cs_dem_boundary_t &bdry,
    const double pos_xyz[3],
    const double quat_xyzw[4],
    const double twist_lin[3],
    const double twist_ang[3],
    uint32_t age_ms = 0u,
    uint32_t valid = 1u
) noexcept {
    return cs_dem_bridge_from_ros2_pose(&bdry, pos_xyz, quat_xyzw, twist_lin, twist_ang, age_ms, valid);
}

inline uint32_t from_unity_pose(
    cs_dem_boundary_t &bdry,
    const double pos_u[3],
    const double quat_u_xyzw[4],
    const double vel_u[3],
    const double omega_u[3],
    uint32_t age_ms = 0u,
    uint32_t valid = 1u
) noexcept {
    return cs_dem_bridge_from_unity_pose(&bdry, pos_u, quat_u_xyzw, vel_u, omega_u, age_ms, valid);
}

inline uint32_t from_eskf_ned(
    cs_dem_boundary_t &bdry,
    const double pos_ned[3],
    const double quat_b2ned_wxyz[4],
    const double vel_ned[3],
    const double omega_ned[3],
    uint32_t age_ms = 0u,
    uint32_t valid = 1u
) noexcept {
    return cs_dem_bridge_from_eskf_ned(&bdry, pos_ned, quat_b2ned_wxyz, vel_ned, omega_ned, age_ms, valid);
}

inline void wrench_world_to_body(
    const cs_dem_boundary_t &bdry,
    const cs_dem_bdry_wrench_t &wrench_w,
    double out_force_b[3],
    double out_torque_b[3]
) noexcept {
    cs_dem_bridge_wrench_world_to_body(&bdry, &wrench_w, out_force_b, out_torque_b);
}

inline void wrench_world_to_unity(
    const cs_dem_bdry_wrench_t &wrench_w,
    double out_force_u[3],
    double out_torque_u[3]
) noexcept {
    cs_dem_bridge_wrench_world_to_unity(&wrench_w, out_force_u, out_torque_u);
}

} /* namespace bridge */

/* ========================================================================= */
/* 5. RAII 0-Heap Engine Handle (Non-Copyable, Movable, Exception-Free)      */
/* ========================================================================= */
class Engine {
public:
    Engine() noexcept = default;
    ~Engine() noexcept { detach(); }

    Engine(const Engine &) = delete;
    Engine &operator=(const Engine &) = delete;

    Engine(Engine &&other) noexcept : ctx_(other.ctx_) {
        other.ctx_ = nullptr;
    }

    Engine &operator=(Engine &&other) noexcept {
        if (this != &other) {
            detach();
            ctx_ = other.ctx_;
            other.ctx_ = nullptr;
        }
        return *this;
    }

    void detach() noexcept {
        ctx_ = nullptr;
    }

    bool is_initialized() const noexcept { return ctx_ != nullptr; }
    cs_dem_ctx_t *raw() noexcept { return ctx_; }
    const cs_dem_ctx_t *raw() const noexcept { return ctx_; }

    /* Static ABI & Preset Helpers */
    static uint32_t abi_version() noexcept {
        return cs_dem_get_abi_version();
    }

    static const char *status_string(cs_dem_status_t st) noexcept {
        return cs_dem_status_string(st);
    }

    static cs_dem_status_t default_config(
        cs_dem_accuracy_mode_t mode,
        cs_dem_cfg_t &out_cfg
    ) noexcept {
        return cs_dem_default_config(mode, &out_cfg);
    }

    static void default_field(cs_dem_field_cfg_t &out_field) noexcept {
        cs_dem_default_field(&out_field);
    }

    static void default_mat_pair(cs_dem_mat_pair_t &out_pair) noexcept {
        cs_dem_default_mat_pair(&out_pair);
    }

    static std::size_t workspace_size(const cs_dem_cfg_t &cfg) noexcept {
        return cs_dem_workspace_size(&cfg);
    }

    static cs_dem_status_t apply_preset(
        cs_dem_preset_t preset,
        cs_dem_cfg_t *cfg_opt,
        cs_dem_mat_pair_t *mat_opt = nullptr,
        cs_dem_field_cfg_t *field_opt = nullptr
    ) noexcept {
        return cs_dem_apply_preset(preset, cfg_opt, mat_opt, field_opt);
    }

    static uint32_t recommended_max_age_ms(cs_dem_preset_t preset) noexcept {
        return cs_dem_preset_recommended_max_age_ms(preset);
    }

    /* Initialization inside caller-owned 64 B aligned static arena */
    cs_dem_status_t init(
        void *workspace_mem,
        std::size_t workspace_bytes,
        const cs_dem_cfg_t &cfg,
        const cs_dem_license_blob_t *license_opt = nullptr
    ) noexcept {
        cs_dem_ctx_t *new_ctx = nullptr;
        const cs_dem_status_t st = cs_dem_init(
            workspace_mem, workspace_bytes, &cfg, license_opt, &new_ctx
        );
        if (st == CS_DEM_OK) {
            ctx_ = new_ctx;
        }
        return st;
    }

    template <std::size_t Bytes>
    cs_dem_status_t init(
        StaticArena<Bytes> &arena,
        const cs_dem_cfg_t &cfg,
        const cs_dem_license_blob_t *license_opt = nullptr
    ) noexcept {
        return init(arena.data(), arena.size(), cfg, license_opt);
    }

    cs_dem_status_t reset() noexcept {
        return cs_dem_reset(ctx_);
    }

    cs_dem_status_t set_bodies(const cs_dem_body_desc_t *bodies, uint32_t num_bodies) noexcept {
        return cs_dem_set_bodies(ctx_, bodies, num_bodies);
    }

    template <std::size_t N>
    cs_dem_status_t set_bodies(const std::array<cs_dem_body_desc_t, N> &bodies) noexcept {
        return cs_dem_set_bodies(ctx_, bodies.data(), static_cast<uint32_t>(N));
    }

    cs_dem_status_t set_material_pair(
        uint32_t mat_a,
        uint32_t mat_b,
        const cs_dem_mat_pair_t &pair_law
    ) noexcept {
        return cs_dem_set_material_pair(ctx_, mat_a, mat_b, &pair_law);
    }

    cs_dem_status_t set_field(const cs_dem_field_cfg_t &field) noexcept {
        return cs_dem_set_field(ctx_, &field);
    }

    cs_dem_status_t set_boundaries(const cs_dem_boundary_t *boundaries, uint32_t num_boundaries) noexcept {
        return cs_dem_set_boundaries(ctx_, boundaries, num_boundaries);
    }

    template <std::size_t B>
    cs_dem_status_t set_boundaries(const std::array<cs_dem_boundary_t, B> &boundaries) noexcept {
        return cs_dem_set_boundaries(ctx_, boundaries.data(), static_cast<uint32_t>(B));
    }

    cs_dem_status_t step_frame(
        cs_dem_state_view_t &state,
        double dt_frame_s,
        uint32_t substeps,
        cs_dem_bdry_wrench_t *out_wrenches_opt = nullptr,
        cs_dem_step_stats_t *out_stats_opt = nullptr
    ) noexcept {
        return cs_dem_step_frame(ctx_, &state, dt_frame_s, substeps, out_wrenches_opt, out_stats_opt);
    }

    cs_dem_status_t audit_clearance(
        const cs_dem_state_view_t &state,
        ClearanceAudit &out_audit
    ) const noexcept {
        return cs_dem_audit_clearance(
            ctx_, &state, &out_audit.min_body_gap_m, &out_audit.min_bdry_gap_m
        );
    }

    cs_dem_status_t diagnostics(cs_dem_diag_t &out_diag) const noexcept {
        return cs_dem_get_diagnostics(ctx_, &out_diag);
    }

private:
    cs_dem_ctx_t *ctx_{nullptr};
};

} /* namespace dem */
} /* namespace corescalar */

#endif /* CS_DEM_RAII_HPP */
