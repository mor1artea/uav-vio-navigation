#include "vio/output.h"

#include <cstdio>

namespace vio {

std::string vio_csv_header(bool quality, bool fault_column) {
    std::string h = "#timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z,v_x,v_y,v_z,bg_x,bg_y,bg_z,"
                    "ba_x,ba_y,ba_z,td_ms,td_sigma_ms,baro_bias";
    for (int i = 0; i < 6; ++i)
        for (int j = i; j < 6; ++j) h += ",Cpose_" + std::to_string(i) + std::to_string(j);
    for (int i = 0; i < 3; ++i)
        for (int j = i; j < 3; ++j) h += ",Cvel_" + std::to_string(i) + std::to_string(j);
    return h + ",static,n_msckf,n_landmarks,n_rejected,n_no_geometry,n_landmark_rejected,update_rejected,"
               "ms_track,ms_propagate,ms_update" +
           (quality ? std::string(",q_state,q_score,q_fails,q_sigma_v,q_features,q_cells,q_pos_valid,"
                                  "q_vel_valid,q_poserr463,e1_flag,e1_a_lat,e1_range,img_brightness,img_blur,q_caps,q_var_growth")
                    : std::string()) +
           (fault_column ? ",fault" : "") + "\n";
}

void write_vio_csv_row(std::ostream& out, const OutputRecord& r, bool fault_column) {
    const State& s = r.state;
    const FrameNumbers& k = r.k;
    const Eigen::Matrix<double, 9, 9>& C = r.C;
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "%lld,%.6f,%.6f,%.6f,%.9f,%.9f,%.9f,%.9f,%.6f,%.6f,%.6f,%.7f,%.7f,%.7f,%.6f,%.6f,"
                  "%.6f,%.4f,%.4f,%.4f",
                  static_cast<long long>(s.t), s.p.x(), s.p.y(), s.p.z(), s.q.w(), s.q.x(),
                  s.q.y(), s.q.z(), s.v.x(), s.v.y(), s.v.z(), s.bg.x(), s.bg.y(), s.bg.z(),
                  s.ba.x(), s.ba.y(), s.ba.z(), r.td * 1e3, r.td_sigma * 1e3, r.baro_bias);
    out << buf;
    for (int i = 0; i < 6; ++i)
        for (int j = i; j < 6; ++j) {
            std::snprintf(buf, sizeof(buf), ",%.6e", C(i, j));
            out << buf;
        }
    for (int i = 6; i < 9; ++i)
        for (int j = i; j < 9; ++j) {
            std::snprintf(buf, sizeof(buf), ",%.6e", C(i, j));
            out << buf;
        }
    std::snprintf(buf, sizeof(buf), ",%d,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f", k.zupt, k.n_msckf,
                  k.n_landmarks, k.n_rejected, k.n_no_geometry, k.n_landmark_rejected,
                  k.update_rejected ? 1 : 0, k.ms_track, k.ms_propagate, k.ms_update);
    out << buf;
    if (r.quality_on) {
        const QualityNumbers& n = r.qn;
        std::snprintf(buf, sizeof(buf), ",%d,%d,%u,%.4f,%d,%d,%d,%d,%.4f,%d,%.4f,%.4f,%.2f,%.2f,%u,%.4f",
                      static_cast<int>(n.q.state), n.q.score, n.q.fails, n.q.sigma_v, n.features, n.cells,
                      n.out.position_valid ? 1 : 0, n.out.velocity_valid ? 1 : 0, n.poserr, n.e1.flag ? 1 : 0,
                      n.e1.a_lat, n.e1.range, n.brightness, n.blur, n.q.caps, n.q.vel_var_growth);
        out << buf;
    }
    if (fault_column) out << ',' << r.faults;
    out << '\n';
}

OdometryMessage make_odometry(const OutputRecord& r, double gyro_noise_density, double rate_window_s,
                              uint8_t reset_counter) {
    const State& ws = r.state;
    OdometryMessage m;
    m.time_usec = static_cast<uint64_t>(ws.t / 1000);
    m.p = ws.p;
    m.q = ws.q;
    m.v_body = ws.q.conjugate() * ws.v;
    m.rates = r.gyro - ws.bg;
    m.pose_cov = r.C.block<6, 6>(0, 0);
    m.vel_cov.block<3, 3>(0, 0) = body_velocity_covariance(ws.q, ws.v, r.C);
    const double white = gyro_noise_density * gyro_noise_density / rate_window_s;
    m.vel_cov.block<3, 3>(3, 3) = r.C_bg + white * Eigen::Matrix3d::Identity();
    // Never a valid position or velocity with a non-finite value in it.
    m.position_valid = r.decision.position_valid && ws.p.allFinite() && ws.q.coeffs().allFinite() &&
                       m.pose_cov.allFinite();
    m.velocity_valid = m.position_valid && r.decision.velocity_valid && m.v_body.allFinite() &&
                       m.vel_cov.block<3, 3>(0, 0).allFinite();
    m.quality = static_cast<int8_t>(m.position_valid ? r.decision.quality : -1);
    m.reset_counter = reset_counter;
    return m;
}

}  // namespace vio
