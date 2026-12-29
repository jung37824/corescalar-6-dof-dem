/* =========================================================================
 * examples/ex03_gripper_cosim.c
 * CoreScalar DEM v1.0.0 — Industrial Example 03: Parallel Gripper Co-Sim
 * Demonstrates:
 *   - CS_DEM_PRESET_ROBOT_GRIPPER preset & header-only cs_dem_cosim_bridge.h
 *   - ROS 2 geometry_msgs (xyzw) 2-jaw OBB grasp & lift of a workpiece
 *   - Body-frame wrist F/T readout + Unity LH Y-up wrench conversion
 *   - Fail-safe Stale-Hold lockout (age_ms > max_age_ms => 0.0000 mm runaway)
 * Pure C99 | 0 B Dynamic Heap | Stack <= 1,024 B
 * ========================================================================= */
#include "cs_dem.h"
#include "cs_dem_presets.h"
#include "cs_dem_cosim_bridge.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned char        g_arena[4u * 1024u * 1024u] __attribute__((aligned(64)));
static cs_dem_body_desc_t   g_bodies[2];
static cs_dem_boundary_t    g_bdries[3];
static cs_dem_bdry_wrench_t g_wrenches[3];
static cs_dem_field_cfg_t   g_field;

int main(void) {
    cs_dem_cfg_t cfg;
    cs_dem_mat_pair_t mat;
    cs_dem_ctx_t *ctx = NULL;
    cs_dem_state_view_t state;
    cs_dem_diag_t diag;
    double pos[6]  = { 0.0, 0.0, 0.016,   0.06, 0.0, 0.014 };
    double quat[8] = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 };
    double vel[6]  = { 0.0, 0.0, 0.0,     0.0, 0.0, 0.0 };
    double omg[6]  = { 0.0, 0.0, 0.0,     0.0, 0.0, 0.0 };
    const double q_ros_id[4] = { 0.0, 0.0, 0.0, 1.0 }; /* ROS 2 scalar-last xyzw */
    const double zero3[3]    = { 0.0, 0.0, 0.0 };
    double jaw_half = 0.030, jaw_z = 0.018;
    double peak_grip_fx = 0.0, min_gap_ever = 1.0e30;
    double z_before_stale = 0.0, unity_f[3] = {0.0, 0.0, 0.0};
    uint32_t f, stale_latched = 0u;

    if (cs_dem_apply_preset(CS_DEM_PRESET_ROBOT_GRIPPER, &cfg, &mat, &g_field) != CS_DEM_OK) return 1;
    cfg.max_bodies = 16u;
    cfg.max_boundaries = 4u;
    cfg.max_pairs = 128u;
    cfg.d_hat_m = 8.0e-4;
    mat.mu_static = 0.90;
    mat.mu_dynamic = 0.80;

    if (cs_dem_workspace_size(&cfg) > sizeof(g_arena)) return 2;
    if (cs_dem_init(g_arena, sizeof(g_arena), &cfg, NULL, &ctx) != CS_DEM_OK) return 3;
    if (cs_dem_set_material_pair(ctx, 0u, 0u, &mat) != CS_DEM_OK) return 4;
    if (cs_dem_set_field(ctx, &g_field) != CS_DEM_OK) return 5;

    memset(g_bodies, 0, sizeof(g_bodies));
    /* Body 0: Target sphere workpiece (m=0.15 kg, r=0.015 m) */
    g_bodies[0].shape_type = CS_DEM_SHAPE_SPHERE;
    g_bodies[0].mass_kg = 0.15; g_bodies[0].radius_m = 0.015;
    g_bodies[0].c_lin = 0.05; g_bodies[0].c_ang = 1.0e-5;
    g_bodies[0].inertia_body[0] = g_bodies[0].inertia_body[1] = g_bodies[0].inertia_body[2] = 0.4 * 0.15 * 0.015 * 0.015;
    /* Body 1: Bystander 2-sphere clump resting nearby on table */
    g_bodies[1].shape_type = CS_DEM_SHAPE_CLUMP;
    g_bodies[1].mass_kg = 0.12; g_bodies[1].num_sub_spheres = 2u;
    g_bodies[1].c_lin = 0.05; g_bodies[1].c_ang = 1.0e-5;
    g_bodies[1].inertia_body[0] = 6.0e-6; g_bodies[1].inertia_body[1] = 1.5e-5; g_bodies[1].inertia_body[2] = 1.5e-5;
    g_bodies[1].sub_offset_b[0][1] = -0.010; g_bodies[1].sub_radius_m[0] = 0.010;
    g_bodies[1].sub_offset_b[1][1] =  0.010; g_bodies[1].sub_radius_m[1] = 0.010;
    if (cs_dem_set_bodies(ctx, g_bodies, 2u) != CS_DEM_OK) return 6;

    /* Boundaries: [0]=table plane z=0, [1]=left OBB jaw, [2]=right OBB jaw */
    memset(g_bdries, 0, sizeof(g_bdries));
    g_bdries[0].bdry_type = CS_DEM_BDRY_PLANE; g_bdries[0].valid = 1u; g_bdries[0].quat[0] = 1.0;
    g_bdries[1].bdry_type = CS_DEM_BDRY_OBB;   g_bdries[1].valid = 1u;
    g_bdries[1].extents[0] = 0.006; g_bdries[1].extents[1] = 0.020; g_bdries[1].extents[2] = 0.018;
    g_bdries[1].max_age_ms = cs_dem_preset_recommended_max_age_ms(CS_DEM_PRESET_ROBOT_GRIPPER);
    g_bdries[2] = g_bdries[1];

    memset(&state, 0, sizeof(state));
    state.pos = pos; state.quat = quat; state.vel = vel; state.omega = omg;

    /* Phase A (0..19): Close jaws onto workpiece; Phase B (20..49): Lift upward;
     * Phase C (50..59): Inject stale command (age_ms=35 > 20 ms) => Stale-Hold lockout */
    for (f = 0u; f < 60u; ++f) {
        double pL[3], pR[3], vL[3] = {0.0, 0.0, 0.0}, vR[3] = {0.0, 0.0, 0.0};
        double f_body[3], t_body[3], gb = 0.0, gw = 0.0;
        uint32_t age_ms = 2u;

        if (f < 20u) {
            double v_close = 0.044;
            vL[0] =  v_close;
            vR[0] = -v_close;
        } else if (f < 50u) {
            vL[2] = 0.14;
            vR[2] = 0.14;
        } else {
            /* Simulated comms drop: stale command tries to slam jaws at +2.0 m/s */
            age_ms = 35u;
            vL[2] = 2.0;
            vR[2] = 2.0;
            if (f == 50u) { z_before_stale = jaw_z; }
        }

        pL[0] = -jaw_half; pL[1] = 0.0; pL[2] = jaw_z;
        pR[0] =  jaw_half; pR[1] = 0.0; pR[2] = jaw_z;

        stale_latched |= cs_dem_bridge_from_ros2_pose(&g_bdries[1], pL, q_ros_id, vL, zero3, age_ms, 1u);
        stale_latched |= cs_dem_bridge_from_ros2_pose(&g_bdries[2], pR, q_ros_id, vR, zero3, age_ms, 1u);

        if (f >= 50u && (g_bdries[1].vel[2] != 0.0 || g_bdries[2].vel[2] != 0.0)) return 13;
        if (cs_dem_set_boundaries(ctx, g_bdries, 3u) != CS_DEM_OK) return 7;
        if (cs_dem_step_frame(ctx, &state, 0.01, 5u, g_wrenches, NULL) != CS_DEM_OK) return 8;
        if (cs_dem_audit_clearance(ctx, &state, &gb, &gw) != CS_DEM_OK) return 9;
        if (gb < 0.0 || gw < 0.0 || !isfinite(gb) || !isfinite(gw)) {
            fprintf(stderr, "[FAIL] ex03 penetration frame=%u: gb=%.6e gw=%.6e\n", f, gb, gw);
            return 10;
        }
        if (gb < min_gap_ever) { min_gap_ever = gb; }
        if (gw < min_gap_ever) { min_gap_ever = gw; }

        cs_dem_bridge_wrench_world_to_body(&g_bdries[1], &g_wrenches[1], f_body, t_body);
        if (fabs(f_body[0]) > peak_grip_fx) { peak_grip_fx = fabs(f_body[0]); }
        if (f == 45u) {
            cs_dem_bridge_wrench_world_to_unity(&g_wrenches[1], unity_f, NULL);
        }

        /* Advance nominal commanded pose only while command is fresh */
        if (age_ms <= g_bdries[1].max_age_ms) {
            jaw_half -= vL[0] * 0.01;
            jaw_z    += vL[2] * 0.01;
        }
    }

    if (cs_dem_get_diagnostics(ctx, &diag) != CS_DEM_OK) return 11;
    {
        double stale_runaway = fabs(g_bdries[1].pos[2] - z_before_stale);
        if (stale_latched == 0u || stale_runaway > 1.0e-12 || !(pos[2] > 0.040) || !(peak_grip_fx > 1.0) || diag.heap_alloc_bytes != 0u) {
            fprintf(stderr, "[FAIL] ex03 lift_z=%.4f peak_fx=%.3f stale_runaway=%.3e\n", pos[2], peak_grip_fx, stale_runaway);
            return 12;
        }
        printf("[EX03] ROS 2/Unity Gripper Co-Sim: lift_z=%.4f m, peak_jaw_|Fx_b|=%.2f N, unity_Fy=%.2f N, stale_runaway=%.4f mm, min_fp64_gap=%.6f m, heap=0 B (PASS)\n",
               pos[2], peak_grip_fx, unity_f[1], 1000.0 * stale_runaway, min_gap_ever);
    }
    return 0;
}
