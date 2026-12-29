/* =========================================================================
 * examples/ex02_rotating_drum.c
 * CoreScalar DEM v1.0.0 — Industrial Example 02: 20 RPM Rotating Drum Mixer
 * Demonstrates:
 *   - CS_DEM_PRESET_ROTATING_DRUM preset & static-arena 0-Heap execution
 *   - Hollow cylindrical drum (20 RPM = 2.0944 rad/s) + 4 rotating OBB lifters
 *   - 24 mixed spheres & 2-sphere clumps tumbling inside the drum
 *   - Steady-state driving torque tau_y, net vertical load Fz & 0.0000 mm audit
 * Pure C99 | 0 B Dynamic Heap | Stack <= 1,024 B
 * ========================================================================= */
#include "cs_dem.h"
#include "cs_dem_presets.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define EX02_NUM_BODIES 24u
#define EX02_NUM_BDRIES  7u

static unsigned char        g_arena[4u * 1024u * 1024u] __attribute__((aligned(64)));
static cs_dem_body_desc_t   g_bodies[EX02_NUM_BODIES];
static cs_dem_boundary_t    g_bdries[EX02_NUM_BDRIES];
static cs_dem_bdry_wrench_t g_wrenches[EX02_NUM_BDRIES];
static cs_dem_field_cfg_t   g_field;

static double g_pos[EX02_NUM_BODIES * 3u];
static double g_quat[EX02_NUM_BODIES * 4u];
static double g_vel[EX02_NUM_BODIES * 3u];
static double g_omg[EX02_NUM_BODIES * 3u];

int main(void) {
    cs_dem_cfg_t cfg;
    cs_dem_mat_pair_t mat;
    cs_dem_ctx_t *ctx = NULL;
    cs_dem_state_view_t state;
    cs_dem_diag_t diag;
    const double s45 = 0.70710678118654752440;
    const double omega_drum = 2.09439510239319549231; /* 20 RPM about +Y */
    const double r_drum = 0.120;
    const double dt_f = 0.01;
    uint32_t i, f, k;
    double total_mass = 0.0, min_gap_ever = 1.0e30;
    double avg_tau_y = 0.0, avg_fz = 0.0, avg_x = 0.0;

    if (cs_dem_apply_preset(CS_DEM_PRESET_ROTATING_DRUM, &cfg, &mat, &g_field) != CS_DEM_OK) return 1;
    cfg.max_bodies = 64u;
    cfg.max_boundaries = 8u;
    cfg.max_pairs = 2048u;
    cfg.d_hat_m = 1.0e-3;
    cfg.margin_frame_m = 0.028;

    if (cs_dem_workspace_size(&cfg) > sizeof(g_arena)) return 2;
    if (cs_dem_init(g_arena, sizeof(g_arena), &cfg, NULL, &ctx) != CS_DEM_OK) return 3;
    if (cs_dem_set_material_pair(ctx, 0u, 0u, &mat) != CS_DEM_OK) return 4;
    if (cs_dem_set_field(ctx, &g_field) != CS_DEM_OK) return 5;

    memset(g_bodies, 0, sizeof(g_bodies));
    memset(g_pos, 0, sizeof(g_pos));
    memset(g_quat, 0, sizeof(g_quat));
    memset(g_vel, 0, sizeof(g_vel));
    memset(g_omg, 0, sizeof(g_omg));

    for (i = 0u; i < EX02_NUM_BODIES; ++i) {
        uint32_t ix = i % 4u;
        uint32_t iy = (i / 4u) % 3u;
        uint32_t iz = i / 12u;
        g_pos[i*3u+0u] = -0.045 + (double)ix * 0.030;
        g_pos[i*3u+1u] = -0.040 + (double)iy * 0.040;
        g_pos[i*3u+2u] = -0.065 + (double)iz * 0.030;
        g_quat[i*4u+0u] = 1.0;
        if ((i & 1u) == 0u) {
            double r = 0.011, m = 0.035;
            g_bodies[i].shape_type = CS_DEM_SHAPE_SPHERE;
            g_bodies[i].mass_kg = m; g_bodies[i].radius_m = r;
            g_bodies[i].inertia_body[0] = g_bodies[i].inertia_body[1] = g_bodies[i].inertia_body[2] = 0.4 * m * r * r;
        } else {
            double m = 0.040;
            g_bodies[i].shape_type = CS_DEM_SHAPE_CLUMP;
            g_bodies[i].mass_kg = m; g_bodies[i].num_sub_spheres = 2u;
            g_bodies[i].inertia_body[0] = 2.0e-6; g_bodies[i].inertia_body[1] = 4.5e-6; g_bodies[i].inertia_body[2] = 4.5e-6;
            g_bodies[i].sub_offset_b[0][0] = -0.006; g_bodies[i].sub_radius_m[0] = 0.0075;
            g_bodies[i].sub_offset_b[1][0] =  0.006; g_bodies[i].sub_radius_m[1] = 0.0075;
        }
        g_bodies[i].c_lin = 0.02;
        g_bodies[i].c_ang = 1.0e-5;
        total_mass += g_bodies[i].mass_kg;
    }
    if (cs_dem_set_bodies(ctx, g_bodies, EX02_NUM_BODIES) != CS_DEM_OK) return 6;

    /* Boundaries: [0]=drum cylinder (Y-axis), [1,2]=front/back end caps, [3..6]=4 rotating OBB lifters */
    memset(g_bdries, 0, sizeof(g_bdries));
    g_bdries[0].bdry_type = CS_DEM_BDRY_CYLINDER; g_bdries[0].valid = 1u; g_bdries[0].inward_flag = 1u;
    g_bdries[0].quat[0] = s45; g_bdries[0].quat[1] = s45;
    g_bdries[0].extents[0] = r_drum; g_bdries[0].extents[1] = r_drum; g_bdries[0].extents[2] = 0.090;
    g_bdries[0].omega[1] = omega_drum;

    g_bdries[1].bdry_type = CS_DEM_BDRY_PLANE; g_bdries[1].valid = 1u;
    g_bdries[1].pos[1] = -0.085; g_bdries[1].quat[0] = s45; g_bdries[1].quat[1] = -s45;
    g_bdries[2].bdry_type = CS_DEM_BDRY_PLANE; g_bdries[2].valid = 1u;
    g_bdries[2].pos[1] =  0.085; g_bdries[2].quat[0] = s45; g_bdries[2].quat[1] =  s45;

    for (k = 0u; k < 4u; ++k) {
        cs_dem_boundary_t *lf = &g_bdries[3u + k];
        lf->bdry_type = CS_DEM_BDRY_OBB;
        lf->valid = 1u;
        lf->extents[0] = 0.006; /* radial thickness */
        lf->extents[1] = 0.080; /* axial span along Y */
        lf->extents[2] = 0.004; /* tangential thickness */
    }

    memset(&state, 0, sizeof(state));
    state.pos = g_pos; state.quat = g_quat; state.vel = g_vel; state.omega = g_omg;

    for (f = 0u; f < 75u; ++f) {
        double t_now = (double)f * dt_f;
        double gb = 0.0, gw = 0.0;
        /* Update 4 lifter OBB poses along drum inner perimeter (radius r_lifter) */
        for (k = 0u; k < 4u; ++k) {
            double phi = omega_drum * t_now + (double)k * 1.5707963267948966;
            double r_lf = r_drum - 0.008;
            double px = r_lf * cos(phi);
            double pz = -r_lf * sin(phi);
            cs_dem_boundary_t *lf = &g_bdries[3u + k];
            lf->pos[0] = px; lf->pos[1] = 0.0; lf->pos[2] = pz;
            lf->quat[0] = cos(0.5 * phi); lf->quat[1] = 0.0; lf->quat[2] = sin(0.5 * phi); lf->quat[3] = 0.0;
            /* Rigid-body velocity v = omega_y x r = (+omega*pz, 0, -omega*px) */
            lf->vel[0] = omega_drum * pz; lf->vel[1] = 0.0; lf->vel[2] = -omega_drum * px;
            lf->omega[0] = 0.0; lf->omega[1] = omega_drum; lf->omega[2] = 0.0;
        }
        if (cs_dem_set_boundaries(ctx, g_bdries, EX02_NUM_BDRIES) != CS_DEM_OK) return 7;
        if (cs_dem_step_frame(ctx, &state, dt_f, 4u, g_wrenches, NULL) != CS_DEM_OK) return 8;
        if (cs_dem_audit_clearance(ctx, &state, &gb, &gw) != CS_DEM_OK) return 9;
        if (gb < 0.0 || gw < 0.0 || !isfinite(gb) || !isfinite(gw)) {
            fprintf(stderr, "[FAIL] ex02 penetration frame=%u: gb=%.6e gw=%.6e\n", f, gb, gw);
            return 10;
        }
        if (gb < min_gap_ever) { min_gap_ever = gb; }
        if (gw < min_gap_ever) { min_gap_ever = gw; }
        if (f >= 35u) {
            double fz_step = g_wrenches[0].force_w[2];
            double ty_step = g_wrenches[0].torque_w[1];
            for (k = 0u; k < 4u; ++k) {
                const cs_dem_boundary_t *lf = &g_bdries[3u + k];
                const cs_dem_bdry_wrench_t *lw = &g_wrenches[3u + k];
                fz_step += lw->force_w[2];
                /* Shift lifter wrench torque to drum center (0,0,0): tau_y += (r x F)_y = z*Fx - x*Fz */
                ty_step += lw->torque_w[1] + (lf->pos[2] * lw->force_w[0] - lf->pos[0] * lw->force_w[2]);
            }
            avg_fz += fz_step;
            avg_tau_y += ty_step;
        }
    }
    avg_fz /= 40.0;
    avg_tau_y /= 40.0;
    for (i = 0u; i < EX02_NUM_BODIES; ++i) { avg_x += g_pos[i*3u+0u]; }
    avg_x /= (double)EX02_NUM_BODIES;

    if (cs_dem_get_diagnostics(ctx, &diag) != CS_DEM_OK) return 11;
    {
        double ref_fz = -total_mass * 9.80665;
        double fz_err = fabs(avg_fz - ref_fz) / fabs(ref_fz);
        if (fz_err > 0.08 || !(avg_tau_y < -0.05) || diag.heap_alloc_bytes != 0u) {
            fprintf(stderr, "[FAIL] ex02 Fz=%.3f(ref %.3f) tau_y=%.4f\n", avg_fz, ref_fz, avg_tau_y);
            return 12;
        }
        printf("[EX02] Rotating Drum (20 RPM + 4 Lifters, N=%u): Fz=%.3f N (ref=%.3f N, err=%.2f%%), tau_y=%.4f N*m, avg_x=%.4f m, min_fp64_gap=%.6f m, heap=0 B (PASS)\n",
               EX02_NUM_BODIES, avg_fz, ref_fz, 100.0 * fz_err, avg_tau_y, avg_x, min_gap_ever);
    }
    return 0;
}
