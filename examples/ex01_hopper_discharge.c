/* =========================================================================
 * examples/ex01_hopper_discharge.c
 * CoreScalar DEM v1.0.0 — Industrial Example 01: Conical Hopper Discharge
 * Demonstrates:
 *   - CS_DEM_PRESET_HOPPER_POWDER preset & caller-owned 64 B static arena
 *   - Hollow conical frustum hopper (inward_flag=1) + bottom catch plate
 *   - Polydisperse spheres + 2-sphere clumps discharging through orifice
 *   - Mass flow rate, 6-axis wall/catch reaction wrench & 0.0000 mm audit
 * Pure C99 | 0 B Dynamic Heap | Stack <= 1,024 B
 * ========================================================================= */
#include "cs_dem.h"
#include "cs_dem_presets.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define EX01_NUM_BODIES 36u

static unsigned char        g_arena[4u * 1024u * 1024u] __attribute__((aligned(64)));
static cs_dem_body_desc_t   g_bodies[EX01_NUM_BODIES];
static cs_dem_boundary_t    g_bdries[2];
static cs_dem_bdry_wrench_t g_wrenches[2];
static cs_dem_field_cfg_t   g_field;

static double g_pos[EX01_NUM_BODIES * 3u];
static double g_quat[EX01_NUM_BODIES * 4u];
static double g_vel[EX01_NUM_BODIES * 3u];
static double g_omg[EX01_NUM_BODIES * 3u];

int main(void) {
    cs_dem_cfg_t cfg;
    cs_dem_mat_pair_t mat;
    cs_dem_ctx_t *ctx = NULL;
    cs_dem_state_view_t state;
    cs_dem_step_stats_t stats;
    cs_dem_diag_t diag;
    uint32_t i, f, discharged = 0u;
    double total_mass = 0.0, discharged_mass = 0.0;
    double min_gap_ever = 1.0e30, peak_hopper_fz = 0.0;

    if (cs_dem_apply_preset(CS_DEM_PRESET_HOPPER_POWDER, &cfg, &mat, &g_field) != CS_DEM_OK) return 1;
    cfg.max_bodies = 64u;
    cfg.max_boundaries = 4u;
    cfg.max_pairs = 2048u;
    cfg.d_hat_m = 1.0e-3;
    cfg.margin_frame_m = 0.025;
    mat.mu_static = 0.25;
    mat.mu_dynamic = 0.20;
    mat.restitution = 0.15;

    if (cs_dem_workspace_size(&cfg) > sizeof(g_arena)) return 2;
    if (cs_dem_init(g_arena, sizeof(g_arena), &cfg, NULL, &ctx) != CS_DEM_OK) return 3;
    if (cs_dem_set_material_pair(ctx, 0u, 0u, &mat) != CS_DEM_OK) return 4;
    if (cs_dem_set_field(ctx, &g_field) != CS_DEM_OK) return 5;

    /* 36 granular particles (mix of spheres & 2-sphere clumps) in 4 stacked rings inside funnel */
    memset(g_bodies, 0, sizeof(g_bodies));
    memset(g_pos, 0, sizeof(g_pos));
    memset(g_quat, 0, sizeof(g_quat));
    memset(g_vel, 0, sizeof(g_vel));
    memset(g_omg, 0, sizeof(g_omg));

    for (i = 0u; i < EX01_NUM_BODIES; ++i) {
        uint32_t layer = i / 9u;
        uint32_t slot  = i % 9u;
        double ring_r  = (slot == 0u) ? 0.0 : 0.026;
        double ang     = (double)(slot - 1u) * (6.28318530717958647692 / 8.0) + (double)layer * 0.35;
        g_pos[i*3u+0u] = ring_r * cos(ang);
        g_pos[i*3u+1u] = ring_r * sin(ang);
        g_pos[i*3u+2u] = 0.005 + (double)layer * 0.026;
        g_quat[i*4u+0u] = 1.0;

        if ((i % 4u) == 3u) {
            double m = 0.024;
            g_bodies[i].shape_type = CS_DEM_SHAPE_CLUMP;
            g_bodies[i].mass_kg = m;
            g_bodies[i].num_sub_spheres = 2u;
            g_bodies[i].inertia_body[0] = 1.2e-6;
            g_bodies[i].inertia_body[1] = 2.6e-6;
            g_bodies[i].inertia_body[2] = 2.6e-6;
            g_bodies[i].sub_offset_b[0][0] = -0.0045; g_bodies[i].sub_radius_m[0] = 0.0055;
            g_bodies[i].sub_offset_b[1][0] =  0.0045; g_bodies[i].sub_radius_m[1] = 0.0055;
        } else {
            double r = ((i % 3u) == 0u) ? 0.0095 : 0.0075;
            double m = ((i % 3u) == 0u) ? 0.025  : 0.015;
            g_bodies[i].shape_type = CS_DEM_SHAPE_SPHERE;
            g_bodies[i].mass_kg = m;
            g_bodies[i].radius_m = r;
            g_bodies[i].inertia_body[0] = g_bodies[i].inertia_body[1] = g_bodies[i].inertia_body[2] = 0.4 * m * r * r;
        }
        g_bodies[i].c_lin = 0.02;
        g_bodies[i].c_ang = 1.0e-5;
        total_mass += g_bodies[i].mass_kg;
    }
    if (cs_dem_set_bodies(ctx, g_bodies, EX01_NUM_BODIES) != CS_DEM_OK) return 6;

    /* Boundary 0: Conical hopper funnel z in [-0.055, +0.055], R_bot=0.028, R_top=0.088 */
    /* Boundary 1: Catch plate plane at z = -0.120 m */
    memset(g_bdries, 0, sizeof(g_bdries));
    g_bdries[0].bdry_type = CS_DEM_BDRY_CYLINDER;
    g_bdries[0].valid = 1u;
    g_bdries[0].inward_flag = 1u;
    g_bdries[0].quat[0] = 1.0;
    g_bdries[0].extents[0] = 0.028;
    g_bdries[0].extents[1] = 0.088;
    g_bdries[0].extents[2] = 0.055;

    g_bdries[1].bdry_type = CS_DEM_BDRY_PLANE;
    g_bdries[1].valid = 1u;
    g_bdries[1].pos[2] = -0.120;
    g_bdries[1].quat[0] = 1.0;

    if (cs_dem_set_boundaries(ctx, g_bdries, 2u) != CS_DEM_OK) return 7;

    memset(&state, 0, sizeof(state));
    state.pos = g_pos; state.quat = g_quat; state.vel = g_vel; state.omega = g_omg;

    for (f = 0u; f < 80u; ++f) {
        double gb = 0.0, gw = 0.0;
        if (cs_dem_step_frame(ctx, &state, 0.01, 4u, g_wrenches, &stats) != CS_DEM_OK) return 8;
        if (cs_dem_audit_clearance(ctx, &state, &gb, &gw) != CS_DEM_OK) return 9;
        if (gb < 0.0 || gw < 0.0 || !isfinite(gb) || !isfinite(gw)) {
            fprintf(stderr, "[FAIL] ex01 penetration at frame %u: gb=%.6e gw=%.6e\n", f, gb, gw);
            return 10;
        }
        if (gb < min_gap_ever) { min_gap_ever = gb; }
        if (gw < min_gap_ever) { min_gap_ever = gw; }
        if (fabs(g_wrenches[0].force_w[2]) > peak_hopper_fz) {
            peak_hopper_fz = fabs(g_wrenches[0].force_w[2]);
        }
    }

    for (i = 0u; i < EX01_NUM_BODIES; ++i) {
        if (g_pos[i*3u+2u] < -0.055) {
            ++discharged;
            discharged_mass += g_bodies[i].mass_kg;
        }
    }

    if (cs_dem_get_diagnostics(ctx, &diag) != CS_DEM_OK) return 11;
    if (discharged < 24u || diag.heap_alloc_bytes != 0u) {
        fprintf(stderr, "[FAIL] ex01 discharged=%u/%u heap=%llu\n",
                discharged, EX01_NUM_BODIES, (unsigned long long)diag.heap_alloc_bytes);
        return 12;
    }

    printf("[EX01] Hopper Discharge (N=%u, 0.80 s): discharged=%u/%u (%.3f/%.3f kg, flow=%.3f kg/s), peak_|Fz_wall|=%.2f N, catch_Fz=%.2f N, min_fp64_gap=%.6f m, heap=0 B (PASS)\n",
           EX01_NUM_BODIES, discharged, EX01_NUM_BODIES, discharged_mass, total_mass,
           discharged_mass / 0.80, peak_hopper_fz, g_wrenches[1].force_w[2], min_gap_ever);
    return 0;
}
