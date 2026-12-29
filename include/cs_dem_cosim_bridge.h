/* =========================================================================
 * include/cs_dem_cosim_bridge.h
 * CoreScalar DEM Engine — Zero-Copy Co-Simulation Bridge & Stale-Hold Guard
 * Header-Only | Pure C99 | 0 B Heap | Zero External CoreScalar Includes
 * Maps: ROS 2 / MuJoCo / Unity / CoreScalar (cs_ins NED, cs_path ENU)
 *       -> cs_dem_boundary_t  &  cs_dem_bdry_wrench_t -> Host Frames
 * ========================================================================= */
#ifndef CS_DEM_COSIM_BRIDGE_H
#define CS_DEM_COSIM_BRIDGE_H

#include "cs_dem.h"
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Normalize scalar-first Hamilton quaternion [w, x, y, z]; fallback to identity
 * on degenerate or non-finite input. */
static inline void cs_dem_bridge_sanitize_quat(
    const double q_in[4],
    double q_out[4]
) {
    double n2;
    if (q_out == NULL) {
        return;
    }
    if (q_in == NULL) {
        q_out[0] = 1.0; q_out[1] = 0.0; q_out[2] = 0.0; q_out[3] = 0.0;
        return;
    }
    n2 = q_in[0] * q_in[0] + q_in[1] * q_in[1] +
         q_in[2] * q_in[2] + q_in[3] * q_in[3];
    if (!(n2 > 1.0e-24) || !isfinite(n2)) {
        q_out[0] = 1.0; q_out[1] = 0.0; q_out[2] = 0.0; q_out[3] = 0.0;
        return;
    }
    {
        double inv_n = 1.0 / sqrt(n2);
        double sign = (q_in[0] < 0.0) ? -1.0 : 1.0;
        q_out[0] = sign * q_in[0] * inv_n;
        q_out[1] = sign * q_in[1] * inv_n;
        q_out[2] = sign * q_in[2] * inv_n;
        q_out[3] = sign * q_in[3] * inv_n;
    }
}

/* Fail-Safe Stale-Hold lockout: zeroes boundary linear/angular velocity when
 * valid == 0 or (max_age_ms > 0 && age_ms > max_age_ms). Returns 1u if latched. */
static inline uint32_t cs_dem_bridge_apply_stale_guard(cs_dem_boundary_t *bdry) {
    if (bdry == NULL) {
        return 1u;
    }
    if (bdry->valid == 0u ||
        (bdry->max_age_ms > 0u && bdry->age_ms > bdry->max_age_ms)) {
        bdry->vel[0]   = 0.0; bdry->vel[1]   = 0.0; bdry->vel[2]   = 0.0;
        bdry->omega[0] = 0.0; bdry->omega[1] = 0.0; bdry->omega[2] = 0.0;
        return 1u;
    }
    return 0u;
}

/* Direct Right-Handed Z-up pose update (MuJoCo / CoreScalar ENU cs_path).
 * Quaternion is scalar-first [w, x, y, z]. */
static inline uint32_t cs_dem_bridge_update_pose_wxyz(
    cs_dem_boundary_t *bdry,
    const double pos_w[3],
    const double quat_wxyz[4],
    const double vel_w[3],
    const double omega_w[3],
    uint32_t age_ms,
    uint32_t valid
) {
    if (bdry == NULL) {
        return 1u;
    }
    bdry->valid  = valid;
    bdry->age_ms = age_ms;
    if (pos_w != NULL) {
        bdry->pos[0] = pos_w[0]; bdry->pos[1] = pos_w[1]; bdry->pos[2] = pos_w[2];
    }
    if (quat_wxyz != NULL) {
        cs_dem_bridge_sanitize_quat(quat_wxyz, bdry->quat);
    }
    if (vel_w != NULL) {
        bdry->vel[0] = vel_w[0]; bdry->vel[1] = vel_w[1]; bdry->vel[2] = vel_w[2];
    }
    if (omega_w != NULL) {
        bdry->omega[0] = omega_w[0]; bdry->omega[1] = omega_w[1]; bdry->omega[2] = omega_w[2];
    }
    return cs_dem_bridge_apply_stale_guard(bdry);
}

/* ROS 2 geometry_msgs Pose/Twist adapter (Right-Handed Z-up, scalar-last [x,y,z,w]). */
static inline uint32_t cs_dem_bridge_from_ros2_pose(
    cs_dem_boundary_t *bdry,
    const double pos_xyz[3],
    const double quat_xyzw[4],
    const double twist_lin[3],
    const double twist_ang[3],
    uint32_t age_ms,
    uint32_t valid
) {
    double q_wxyz[4];
    const double *q_ptr = NULL;
    if (quat_xyzw != NULL) {
        q_wxyz[0] = quat_xyzw[3];
        q_wxyz[1] = quat_xyzw[0];
        q_wxyz[2] = quat_xyzw[1];
        q_wxyz[3] = quat_xyzw[2];
        q_ptr = q_wxyz;
    }
    return cs_dem_bridge_update_pose_wxyz(
        bdry, pos_xyz, q_ptr, twist_lin, twist_ang, age_ms, valid
    );
}

/* Unity Left-Handed Y-up -> CoreScalar Right-Handed Z-up adapter:
 *   p_w = [x_u, z_u, y_u],  v_w = [vx_u, vz_u, vy_u]
 *   q_w = [qw_u, -qx_u, -qz_u, -qy_u] (from Unity scalar-last [qx,qy,qz,qw])
 *   omega_w = [-wx_u, -wz_u, -wy_u] */
static inline uint32_t cs_dem_bridge_from_unity_pose(
    cs_dem_boundary_t *bdry,
    const double pos_u[3],
    const double quat_u_xyzw[4],
    const double vel_u[3],
    const double omega_u[3],
    uint32_t age_ms,
    uint32_t valid
) {
    double p_w[3], q_w[4], v_w[3], w_w[3];
    const double *pp = NULL, *qp = NULL, *vp = NULL, *wp = NULL;
    if (pos_u != NULL) {
        p_w[0] = pos_u[0]; p_w[1] = pos_u[2]; p_w[2] = pos_u[1];
        pp = p_w;
    }
    if (quat_u_xyzw != NULL) {
        q_w[0] =  quat_u_xyzw[3];
        q_w[1] = -quat_u_xyzw[0];
        q_w[2] = -quat_u_xyzw[2];
        q_w[3] = -quat_u_xyzw[1];
        qp = q_w;
    }
    if (vel_u != NULL) {
        v_w[0] = vel_u[0]; v_w[1] = vel_u[2]; v_w[2] = vel_u[1];
        vp = v_w;
    }
    if (omega_u != NULL) {
        w_w[0] = -omega_u[0]; w_w[1] = -omega_u[2]; w_w[2] = -omega_u[1];
        wp = w_w;
    }
    return cs_dem_bridge_update_pose_wxyz(bdry, pp, qp, vp, wp, age_ms, valid);
}

/* CoreScalar ESKF (cs_ins) local NED -> Right-Handed ENU/Z-up adapter:
 *   ENU = [E, N, U] = [y_ned, x_ned, -z_ned]
 *   q_b2enu = q_ned2enu (*) q_b2ned, q_ned2enu = [0, sqrt(0.5), sqrt(0.5), 0] */
static inline uint32_t cs_dem_bridge_from_eskf_ned(
    cs_dem_boundary_t *bdry,
    const double pos_ned[3],
    const double quat_b2ned_wxyz[4],
    const double vel_ned[3],
    const double omega_ned[3],
    uint32_t age_ms,
    uint32_t valid
) {
    double p_enu[3], q_enu[4], v_enu[3], w_enu[3];
    const double *pp = NULL, *qp = NULL, *vp = NULL, *wp = NULL;
    if (pos_ned != NULL) {
        p_enu[0] = pos_ned[1]; p_enu[1] = pos_ned[0]; p_enu[2] = -pos_ned[2];
        pp = p_enu;
    }
    if (quat_b2ned_wxyz != NULL) {
        const double s = 0.70710678118654752440; /* sqrt(0.5) */
        const double bw = quat_b2ned_wxyz[0];
        const double bx = quat_b2ned_wxyz[1];
        const double by = quat_b2ned_wxyz[2];
        const double bz = quat_b2ned_wxyz[3];
        q_enu[0] = -s * (bx + by);
        q_enu[1] =  s * (bw + bz);
        q_enu[2] =  s * (bw - bz);
        q_enu[3] =  s * (by - bx);
        qp = q_enu;
    }
    if (vel_ned != NULL) {
        v_enu[0] = vel_ned[1]; v_enu[1] = vel_ned[0]; v_enu[2] = -vel_ned[2];
        vp = v_enu;
    }
    if (omega_ned != NULL) {
        w_enu[0] = omega_ned[1]; w_enu[1] = omega_ned[0]; w_enu[2] = -omega_ned[2];
        wp = w_enu;
    }
    return cs_dem_bridge_update_pose_wxyz(bdry, pp, qp, vp, wp, age_ms, valid);
}

/* Rotate world-frame 6-axis reaction wrench into boundary body-local frame
 * using R(q_b)^T (for robotic wrist F/T sensors & excavator bucket load cells). */
static inline void cs_dem_bridge_wrench_world_to_body(
    const cs_dem_boundary_t *bdry,
    const cs_dem_bdry_wrench_t *wrench_w,
    double out_force_b[3],
    double out_torque_b[3]
) {
    double q[4], w, x, y, z;
    double r00, r01, r02, r10, r11, r12, r20, r21, r22;
    if (bdry == NULL || wrench_w == NULL) {
        return;
    }
    cs_dem_bridge_sanitize_quat(bdry->quat, q);
    w = q[0]; x = q[1]; y = q[2]; z = q[3];
    r00 = 1.0 - 2.0 * (y * y + z * z); r01 = 2.0 * (x * y - w * z);       r02 = 2.0 * (x * z + w * y);
    r10 = 2.0 * (x * y + w * z);       r11 = 1.0 - 2.0 * (x * x + z * z); r12 = 2.0 * (y * z - w * x);
    r20 = 2.0 * (x * z - w * y);       r21 = 2.0 * (y * z + w * x);       r22 = 1.0 - 2.0 * (x * x + y * y);
    if (out_force_b != NULL) {
        const double *f = wrench_w->force_w;
        out_force_b[0] = r00 * f[0] + r10 * f[1] + r20 * f[2];
        out_force_b[1] = r01 * f[0] + r11 * f[1] + r21 * f[2];
        out_force_b[2] = r02 * f[0] + r12 * f[1] + r22 * f[2];
    }
    if (out_torque_b != NULL) {
        const double *t = wrench_w->torque_w;
        out_torque_b[0] = r00 * t[0] + r10 * t[1] + r20 * t[2];
        out_torque_b[1] = r01 * t[0] + r11 * t[1] + r21 * t[2];
        out_torque_b[2] = r02 * t[0] + r12 * t[1] + r22 * t[2];
    }
}

/* Convert world-frame 6-axis reaction wrench back to Unity LH Y-up frame
 * preserving mechanical power (F_u . v_u + tau_u . omega_u == F_w . v_w + tau_w . omega_w). */
static inline void cs_dem_bridge_wrench_world_to_unity(
    const cs_dem_bdry_wrench_t *wrench_w,
    double out_force_u[3],
    double out_torque_u[3]
) {
    if (wrench_w == NULL) {
        return;
    }
    if (out_force_u != NULL) {
        out_force_u[0] = wrench_w->force_w[0];
        out_force_u[1] = wrench_w->force_w[2];
        out_force_u[2] = wrench_w->force_w[1];
    }
    if (out_torque_u != NULL) {
        out_torque_u[0] = -wrench_w->torque_w[0];
        out_torque_u[1] = -wrench_w->torque_w[2];
        out_torque_u[2] = -wrench_w->torque_w[1];
    }
}

#ifdef __cplusplus
}
#endif
#endif /* CS_DEM_COSIM_BRIDGE_H */
