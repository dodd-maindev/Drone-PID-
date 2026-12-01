#pragma once

#include <array>
#include <cmath>
#include <algorithm>
#include "math/math_utils.hpp"

namespace DroneFormation {

struct Vec3 {
    float x{0.0f}, y{0.0f}, z{0.0f};
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
};

struct DroneState {
    float x{0.0f}, y{0.0f}, z{0.12f};
    float vx_w{0.0f}, vy_w{0.0f}, vz_w{0.0f};
    float roll{0.0f}, pitch{0.0f}, yaw{0.0f};
    float p{0.0f}, q{0.0f}, r{0.0f};
};

/**
 * @brief Bộ điều khiển SMC + High-Gain Observer (hgo_3_dynamics.m) cho 1 Quadrotor X500
 */
class SMCHGOController {
public:
    static constexpr float MASS_KG              = 2.064f;
    static constexpr float GRAVITY              = 9.80f;
    static constexpr float JX                   = 0.02167f;
    static constexpr float JY                   = 0.02167f;
    static constexpr float JZ                   = 0.04000f;
    static constexpr float MAX_TOTAL_THRUST_N   = 34.194f;
    static constexpr float MIXER_ROLL_SCALE_NM  = 5.950f;
    static constexpr float MIXER_PITCH_SCALE_NM = 5.950f;
    static constexpr float MIXER_YAW_SCALE_NM   = 0.5471f;

    void reset(const Vec3& init_pos) {
        eta_des_ = {};
        deta_des_ = {};
        ddeta_des_ = {};
        hgo_init_ = false;
        z_int_ = 0.0f;
        motor_speeds_.fill(0.0f);
        (void)init_pos;
    }

    std::array<float, 4> update(
        const DroneState& st,
        const Vec3& p_des,
        const Vec3& dp_des,
        const Vec3& ddp_des,
        float dt,
        bool armed = true
    ) {
        if (!armed) {
            motor_speeds_.fill(0.0f);
            return motor_speeds_;
        }
        if (dt <= 0.0005f || dt > 0.1f) dt = 0.01f;

        // 1. Position SMC (hệ số quá tắt dần zeta > 1.0, ổn định dưới nhiễu StateEstimator & trễ 100Hz)
        const float ep1_x = DroneMath::clamp(st.x - p_des.x, -2.5f, 2.5f);
        const float ep1_y = DroneMath::clamp(st.y - p_des.y, -2.5f, 2.5f);
        const float ep1_z = DroneMath::clamp(st.z - p_des.z, -2.5f, 2.5f);

        const float ep2_x = DroneMath::clamp(st.vx_w - dp_des.x, -3.5f, 3.5f);
        const float ep2_y = DroneMath::clamp(st.vy_w - dp_des.y, -3.5f, 3.5f);
        const float ep2_z = DroneMath::clamp(st.vz_w - dp_des.z, -3.5f, 3.5f);

        constexpr float alpha_pxy = 0.65f;
        constexpr float kpi1_xy   = 1.40f;
        constexpr float kpi2_xy   = 0.25f;

        constexpr float alpha_pz  = 1.00f;
        constexpr float kpi1_z    = 1.60f;
        constexpr float kpi2_z    = 0.35f;

        const float sp_x = ep2_x + alpha_pxy * ep1_x;
        const float sp_y = ep2_y + alpha_pxy * ep1_y;
        const float sp_z = ep2_z + alpha_pz  * ep1_z;

        z_int_ = DroneMath::clamp(z_int_ + ep1_z * dt, -1.5f, 1.5f);
        float ux = -MASS_KG * (-ddp_des.x + alpha_pxy * ep2_x + kpi1_xy * sp_x + kpi2_xy * std::tanh(sp_x / 1.0f));
        float uy = -MASS_KG * (-ddp_des.y + alpha_pxy * ep2_y + kpi1_xy * sp_y + kpi2_xy * std::tanh(sp_y / 1.0f));
        float uz =  MASS_KG * GRAVITY - MASS_KG * (-ddp_des.z + alpha_pz * ep2_z + kpi1_z * sp_z + kpi2_z * std::tanh(sp_z / 0.8f) + 0.6f * z_int_);

        // Tuyệt đối giữ thăng bằng thẳng đứng khi chân đáp chưa rời mặt đất (z < 0.45m)
        if (st.z < 0.45f) {
            ux = 0.0f;
            uy = 0.0f;
        }

        uz = DroneMath::clamp(uz, MASS_KG * GRAVITY * 0.45f, MAX_TOTAL_THRUST_N * 0.85f);
        const float cos_tilt = std::max(0.85f, std::cos(st.roll) * std::cos(st.pitch));
        uz = DroneMath::clamp(uz / cos_tilt, MASS_KG * GRAVITY * 0.45f, MAX_TOTAL_THRUST_N * 0.85f);
        const float max_horiz = uz * std::tan(15.0f * static_cast<float>(M_PI) / 180.0f);
        const float h_norm = std::sqrt(ux * ux + uy * uy);
        if (h_norm > max_horiz && h_norm > 1e-4f) {
            const float sc = max_horiz / h_norm;
            ux *= sc;
            uy *= sc;
        }

        const float uT = std::sqrt(ux * ux + uy * uy + uz * uz);
        const float cy = std::cos(st.yaw);
        const float sy = std::sin(st.yaw);
        const float u_xb =  cy * ux + sy * uy;
        const float u_yb = -sy * ux + cy * uy;

        const float phi_ref   = std::asin(DroneMath::clamp(-u_yb / std::max(uT, 1.0f), -0.26f, 0.26f));
        const float theta_ref = DroneMath::clamp(std::atan2(u_xb, std::max(uz, 1.0f)), -0.26f, 0.26f);
        const float psi_ref   = 0.0f;

        const Vec3 eta_ref{phi_ref, theta_ref, psi_ref};
        if (!hgo_init_) {
            eta_des_ = eta_ref;
            deta_des_ = {};
            ddeta_des_ = {};
            hgo_init_ = true;
        }

        // 2. High-Gain Observer (hgo_3_dynamics.m: c1=3, c2=3, c3=1) với eps=0.30s ổn định dưới trễ 100Hz Gazebo
        constexpr float c1 = 3.0f, c2 = 3.0f, c3 = 1.0f;
        constexpr float eps = 0.30f;
        const int substeps = std::max(1, static_cast<int>(std::ceil(dt / 0.002f)));
        const float dt_sub = dt / static_cast<float>(substeps);
        for (int s = 0; s < substeps; ++s) {
            Vec3 err_hgo{
                eta_ref.x - eta_des_.x,
                eta_ref.y - eta_des_.y,
                DroneMath::normalize_angle(eta_ref.z - eta_des_.z)
            };
            Vec3 d1{
                deta_des_.x + (c1 / eps) * err_hgo.x,
                deta_des_.y + (c1 / eps) * err_hgo.y,
                deta_des_.z + (c1 / eps) * err_hgo.z
            };
            Vec3 d2{
                ddeta_des_.x + (c2 / (eps * eps)) * err_hgo.x,
                ddeta_des_.y + (c2 / (eps * eps)) * err_hgo.y,
                ddeta_des_.z + (c2 / (eps * eps)) * err_hgo.z
            };
            Vec3 d3{
                (c3 / (eps * eps * eps)) * err_hgo.x,
                (c3 / (eps * eps * eps)) * err_hgo.y,
                (c3 / (eps * eps * eps)) * err_hgo.z
            };
            eta_des_.x   += d1.x * dt_sub;
            eta_des_.y   += d1.y * dt_sub;
            eta_des_.z    = DroneMath::normalize_angle(eta_des_.z + d1.z * dt_sub);
            deta_des_.x   = DroneMath::clamp(deta_des_.x + d2.x * dt_sub, -2.5f, 2.5f);
            deta_des_.y   = DroneMath::clamp(deta_des_.y + d2.y * dt_sub, -2.5f, 2.5f);
            deta_des_.z   = DroneMath::clamp(deta_des_.z + d2.z * dt_sub, -1.5f, 1.5f);
            ddeta_des_.x  = DroneMath::clamp(ddeta_des_.x + d3.x * dt_sub, -3.0f, 3.0f);
            ddeta_des_.y  = DroneMath::clamp(ddeta_des_.y + d3.y * dt_sub, -3.0f, 3.0f);
            ddeta_des_.z  = DroneMath::clamp(ddeta_des_.z + d3.z * dt_sub, -1.5f, 1.5f);
        }

        // 3. Attitude SMC (ổn định pha dưới trễ Gazebo 100Hz + Motor lag, giảm khuếch đại nhiễu HGO)
        const float e_eta1_r = DroneMath::clamp(st.roll  - eta_des_.x, -1.0f, 1.0f);
        const float e_eta1_p = DroneMath::clamp(st.pitch - eta_des_.y, -1.0f, 1.0f);
        const float e_eta1_y = DroneMath::clamp(DroneMath::normalize_angle(st.yaw - eta_des_.z), -1.5f, 1.5f);

        const float e_eta2_r = DroneMath::clamp(st.p - 0.4f * deta_des_.x, -6.0f, 6.0f);
        const float e_eta2_p = DroneMath::clamp(st.q - 0.4f * deta_des_.y, -6.0f, 6.0f);
        const float e_eta2_y = DroneMath::clamp(st.r - 0.4f * deta_des_.z, -4.0f, 4.0f);

        constexpr float alpha_e = 4.0f;
        constexpr float kei1    = 5.5f;
        constexpr float kei2    = 0.35f;

        const float s_r = e_eta2_r + alpha_e * e_eta1_r;
        const float s_p = e_eta2_p + alpha_e * e_eta1_p;
        const float s_y = e_eta2_y + alpha_e * e_eta1_y;

        const float f_phi   = -(JY - JZ) / JX * st.q * st.r;
        const float f_theta = -(JX - JZ) / JY * st.p * st.r;
        const float f_psi   = -(JY - JX) / JZ * st.p * st.q;

        const float tau_r = -JX * (f_phi   + alpha_e * e_eta2_r + kei1 * s_r + kei2 * std::tanh(s_r / 0.35f));
        const float tau_p = -JY * (f_theta + alpha_e * e_eta2_p + kei1 * s_p + kei2 * std::tanh(s_p / 0.35f));
        const float tau_y = -JZ * (f_psi   + alpha_e * e_eta2_y + kei1 * s_y + kei2 * std::tanh(s_y / 0.35f));

        // 4. MotorMixer chuẩn X500 + Slew Rate Limiter
        const float thrust_norm = DroneMath::clamp(uT / MAX_TOTAL_THRUST_N, 0.10f, 0.85f);
        const float roll_norm   = DroneMath::clamp(tau_r / MIXER_ROLL_SCALE_NM,  -0.25f, 0.25f);
        const float pitch_norm  = DroneMath::clamp(tau_p / MIXER_PITCH_SCALE_NM, -0.25f, 0.25f);
        const float yaw_norm    = DroneMath::clamp(tau_y / MIXER_YAW_SCALE_NM,   -0.25f, 0.25f);

        std::array<float, 4> u = {
            thrust_norm - roll_norm - pitch_norm - yaw_norm,
            thrust_norm + roll_norm + pitch_norm - yaw_norm,
            thrust_norm + roll_norm - pitch_norm + yaw_norm,
            thrust_norm - roll_norm + pitch_norm + yaw_norm
        };
        float max_u = *std::max_element(u.begin(), u.end());
        if (max_u > 1.0f) {
            for (auto& v : u) v -= (max_u - 1.0f);
        }
        float min_u = *std::min_element(u.begin(), u.end());
        if (min_u < 0.0f) {
            for (auto& v : u) v += (-min_u);
        }
        constexpr float max_step = 1500.0f;
        for (size_t i = 0; i < 4; ++i) {
            float target_w = 1000.0f * std::sqrt(DroneMath::clamp(u[i], 0.0f, 1.0f));
            float dw = DroneMath::clamp(target_w - motor_speeds_[i], -max_step * dt, max_step * dt);
            motor_speeds_[i] = DroneMath::clamp(motor_speeds_[i] + dw, 0.0f, 1000.0f);
        }
        return motor_speeds_;
    }

    const Vec3& get_eta_des() const { return eta_des_; }

private:
    Vec3 eta_des_{};
    Vec3 deta_des_{};
    Vec3 ddeta_des_{};
    bool hgo_init_{false};
    float z_int_{0.0f};
    std::array<float, 4> motor_speeds_{0.0f, 0.0f, 0.0f, 0.0f};
};

/**
 * @brief Bộ điều khiển Disturbance Observer + Critic-Only RL (Duong et al., 2026) cho 1 Quadrotor X500
 */
class DOCriticFormationController {
public:
    static constexpr float MASS_KG              = 2.064f;
    static constexpr float GRAVITY              = 9.80f;
    static constexpr float JX                   = 0.02167f;
    static constexpr float JY                   = 0.02167f;
    static constexpr float JZ                   = 0.04000f;
    static constexpr float MAX_TOTAL_THRUST_N   = 34.194f;
    static constexpr float MIXER_ROLL_SCALE_NM  = 5.950f;
    static constexpr float MIXER_PITCH_SCALE_NM = 5.950f;
    static constexpr float MIXER_YAW_SCALE_NM   = 0.5471f;

    void set_drone_index(int idx) {
        drone_idx_ = idx;
    }

    void reset(const Vec3& init_pos) {
        // Nghiệm Riccati chuẩn hóa cho X500 (m=2.064, Qp=[2.2,2.2,6,5.5,5.5,5], Qe=[0.25,0.25,0.20,0.08,0.08,0.06])
        static constexpr float kWpBase[9] = {
            4.6503f, 4.6503f, 8.5381f,
            4.5757f, 4.5757f, 5.0872f,
            4.3295f, 4.3295f, 7.1499f
        };
        static constexpr float kWeBase[9] = {
            0.15943f, 0.15943f, 0.17955f,
            0.00691f, 0.00691f, 0.04542f,
            0.02167f, 0.02167f, 0.10119f
        };
        static constexpr float kScales[4] = {0.92f, 0.97f, 1.04f, 1.09f};
        const float sc = kScales[(drone_idx_ >= 0 && drone_idx_ < 4) ? drone_idx_ : 0];
        for (int i = 0; i < 9; ++i) {
            wp_init_[i] = kWpBase[i];
            wp_[i]      = kWpBase[i] * sc;
            we_init_[i] = kWeBase[i];
            we_[i]      = kWeBase[i] * (0.94f + 0.04f * static_cast<float>(drone_idx_));
        }

        xi_p_ = {};
        dp_hat_ = {};
        xi_eta_ = {};
        deta_hat_ = {};
        do_init_ = false;
        up_eff_ = {0.0f, 0.0f, MASS_KG * GRAVITY};
        ue_eff_ = {};
        eta_des_ = {};
        deta_des_ = {};
        ddeta_des_ = {};
        hgo_init_ = false;
        motor_speeds_.fill(0.0f);
        (void)init_pos;
    }

    std::array<float, 4> update(
        const DroneState& st,
        const Vec3& p_des,
        const Vec3& dp_des,
        const Vec3& ddp_des,
        float dt,
        bool armed = true
    ) {
        if (!armed) {
            motor_speeds_.fill(0.0f);
            return motor_speeds_;
        }
        if (dt <= 0.0005f || dt > 0.1f) dt = 0.01f;

        if (!do_init_) {
            constexpr float xi_p_gain = 1.6f;
            constexpr float xi_e_gain = 1.8f;
            xi_p_   = {-st.vx_w * xi_p_gain, -st.vy_w * xi_p_gain, -st.vz_w * xi_p_gain};
            xi_eta_ = {-st.p * xi_e_gain, -st.q * xi_e_gain, -st.r * xi_e_gain};
            dp_hat_ = {};
            deta_hat_ = {};
            do_init_ = true;
        }

        // 1. Sai số vị trí zp = [ep1; ep2] (m, m/s)
        const float ep1[3] = {
            DroneMath::clamp(st.x - p_des.x, -4.5f, 4.5f),
            DroneMath::clamp(st.y - p_des.y, -4.5f, 4.5f),
            DroneMath::clamp(st.z - p_des.z, -4.5f, 4.5f)
        };
        const float ep2[3] = {
            DroneMath::clamp(st.vx_w - dp_des.x, -4.5f, 4.5f),
            DroneMath::clamp(st.vy_w - dp_des.y, -4.5f, 4.5f),
            DroneMath::clamp(st.vz_w - dp_des.z, -4.5f, 4.5f)
        };

        // 2. Translational Critic-Only RL: u^o_p = -0.5 * Rp^-1 * Gp^T * grad_af(zp)^T * Wp
        constexpr float rp[3] = {0.50f, 0.50f, 0.50f};
        constexpr float qp[6] = {2.2f, 2.2f, 6.0f, 5.5f, 5.5f, 5.0f};
        float uo_p[3] = {0.0f, 0.0f, 0.0f};
        for (int i = 0; i < 3; ++i) {
            const float dV_dvi = 2.0f * wp_[i + 3] * ep2[i] + wp_[i + 6] * ep1[i];
            uo_p[i] = -0.5f / (rp[i] * MASS_KG) * dV_dvi;
        }
        // Đảm bảo độ ổn định vòng vị trí từ Critic trên mô hình lực X500 (tương đương lực N)
        float up[3] = {
            uo_p[0] + MASS_KG * (ddp_des.x - dp_hat_.x),
            uo_p[1] + MASS_KG * (ddp_des.y - dp_hat_.y),
            uo_p[2] + MASS_KG * (GRAVITY + ddp_des.z - dp_hat_.z)
        };

        // Cập nhật trọng số Translational Critic NN theo sai số Bellman tách trục (Eq. 54-56)
        constexpr float beta_p1 = 0.05f;
        constexpr float beta_p2 = 0.04f;
        for (int i = 0; i < 3; ++i) {
            const float zi  = ep1[i];
            const float dzi = ep2[i];
            const float dz_plus_gu = uo_p[i] / MASS_KG;
            const float grad_i[3][2] = {
                {2.0f * zi, 0.0f},
                {0.0f,      2.0f * dzi},
                {dzi,       zi}
            };
            const int idxs[3] = {i, i + 3, i + 6};
            float gamma_i[3]{};
            float vdot_i = 0.0f;
            float gamma_n2 = 0.0f;
            for (int a = 0; a < 3; ++a) {
                gamma_i[a] = grad_i[a][0] * dzi + grad_i[a][1] * dz_plus_gu;
                vdot_i += wp_[idxs[a]] * gamma_i[a];
                gamma_n2 += gamma_i[a] * gamma_i[a];
            }
            const float r_cost = qp[i] * zi * zi + qp[i + 3] * dzi * dzi + rp[i] * uo_p[i] * uo_p[i];
            const float eH = vdot_i + r_cost;
            const float zeta = (zi * dzi + dzi * dz_plus_gu < 0.0f) ? 0.0f : 1.0f;
            const float gtw = 2.0f * wp_[i + 3] * dzi + wp_[i + 6] * zi;
            const float scaled = 0.5f * zeta / (MASS_KG * MASS_KG * rp[i]) * gtw;
            const float stab[3] = {0.0f, grad_i[1][1] * scaled, grad_i[2][1] * scaled};
            const float denom = (1.0f + 0.12f * gamma_n2) * (1.0f + 0.12f * gamma_n2);
            for (int a = 0; a < 3; ++a) {
                const int j = idxs[a];
                const float dW = -beta_p1 * gamma_i[a] * eH / denom + beta_p2 * stab[a];
                wp_[j] = DroneMath::clamp(wp_[j] + dW * dt, 0.85f * wp_init_[j], 1.45f * wp_init_[j]);
            }
        }

        // Bảo vệ khi sát mặt đất & kẹp góc nghiêng an toàn
        if (st.z < 0.40f) {
            up[0] = 0.0f;
            up[1] = 0.0f;
        }
        up[2] = DroneMath::clamp(up[2], MASS_KG * GRAVITY * 0.40f, MAX_TOTAL_THRUST_N * 0.90f);
        const float cos_tilt = std::max(0.80f, std::cos(st.roll) * std::cos(st.pitch));
        up[2] = DroneMath::clamp(up[2] / cos_tilt, MASS_KG * GRAVITY * 0.40f, MAX_TOTAL_THRUST_N * 0.90f);
        const float max_horiz = up[2] * std::tan(18.0f * static_cast<float>(M_PI) / 180.0f);
        const float h_norm = std::sqrt(up[0] * up[0] + up[1] * up[1]);
        if (h_norm > max_horiz && h_norm > 1e-4f) {
            const float sc_h = max_horiz / h_norm;
            up[0] *= sc_h;
            up[1] *= sc_h;
        }

        // 3. Decoupling (Eq. 19) -> Góc mong muốn (phi_ref, theta_ref, psi_ref=0)
        const float uT = std::sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
        const float cy = std::cos(st.yaw), sy = std::sin(st.yaw);
        const float u_xb =  cy * up[0] + sy * up[1];
        const float u_yb = -sy * up[0] + cy * up[1];

        const float phi_ref   = std::asin(DroneMath::clamp(-u_yb / std::max(uT, 1.0f), -0.31f, 0.31f));
        const float theta_ref = DroneMath::clamp(std::atan2(u_xb, std::max(up[2], 1.0f)), -0.31f, 0.31f);
        const Vec3 eta_ref{phi_ref, theta_ref, 0.0f};

        if (!hgo_init_) {
            eta_des_ = eta_ref;
            deta_des_ = {};
            ddeta_des_ = {};
            hgo_init_ = true;
        }

        constexpr float c1 = 3.0f, c2 = 3.0f, c3 = 1.0f, eps_h = 0.22f;
        const int substeps = std::max(1, static_cast<int>(std::ceil(dt / 0.002f)));
        const float dt_sub = dt / static_cast<float>(substeps);
        for (int s = 0; s < substeps; ++s) {
            Vec3 e_h{eta_ref.x - eta_des_.x, eta_ref.y - eta_des_.y, DroneMath::normalize_angle(eta_ref.z - eta_des_.z)};
            Vec3 d1{deta_des_.x + (c1 / eps_h) * e_h.x, deta_des_.y + (c1 / eps_h) * e_h.y, deta_des_.z + (c1 / eps_h) * e_h.z};
            Vec3 d2{ddeta_des_.x + (c2 / (eps_h * eps_h)) * e_h.x, ddeta_des_.y + (c2 / (eps_h * eps_h)) * e_h.y, ddeta_des_.z + (c2 / (eps_h * eps_h)) * e_h.z};
            Vec3 d3{(c3 / (eps_h * eps_h * eps_h)) * e_h.x, (c3 / (eps_h * eps_h * eps_h)) * e_h.y, (c3 / (eps_h * eps_h * eps_h)) * e_h.z};
            eta_des_.x += d1.x * dt_sub; eta_des_.y += d1.y * dt_sub;
            eta_des_.z  = DroneMath::normalize_angle(eta_des_.z + d1.z * dt_sub);
            deta_des_.x = DroneMath::clamp(deta_des_.x + d2.x * dt_sub, -3.5f, 3.5f);
            deta_des_.y = DroneMath::clamp(deta_des_.y + d2.y * dt_sub, -3.5f, 3.5f);
            deta_des_.z = DroneMath::clamp(deta_des_.z + d2.z * dt_sub, -2.0f, 2.0f);
            ddeta_des_.x = DroneMath::clamp(ddeta_des_.x + d3.x * dt_sub, -5.0f, 5.0f);
            ddeta_des_.y = DroneMath::clamp(ddeta_des_.y + d3.y * dt_sub, -5.0f, 5.0f);
            ddeta_des_.z = DroneMath::clamp(ddeta_des_.z + d3.z * dt_sub, -2.5f, 2.5f);
        }

        // 4. Rotational Critic-Only RL + Rotational DO (Eq. 24, 26, 48-56)
        const float e_eta[3] = {
            DroneMath::clamp(st.roll  - eta_des_.x, -1.0f, 1.0f),
            DroneMath::clamp(st.pitch - eta_des_.y, -1.0f, 1.0f),
            DroneMath::clamp(DroneMath::normalize_angle(st.yaw - eta_des_.z), -1.5f, 1.5f)
        };
        const float de_eta[3] = {
            DroneMath::clamp(st.p - 0.35f * deta_des_.x, -6.0f, 6.0f),
            DroneMath::clamp(st.q - 0.35f * deta_des_.y, -6.0f, 6.0f),
            DroneMath::clamp(st.r - 0.35f * deta_des_.z, -4.0f, 4.0f)
        };
        constexpr float J[3]  = {JX, JY, JZ};
        constexpr float re[3] = {1.0f, 1.0f, 8.0f};
        constexpr float qe[6] = {0.25f, 0.25f, 0.20f, 0.08f, 0.08f, 0.06f};
        const float cor[3] = {
            (JZ - JY) * st.q * st.r,
            (JX - JZ) * st.p * st.r,
            (JY - JX) * st.p * st.q
        };

        float uo_e[3]{};
        for (int i = 0; i < 3; ++i) {
            const float dV_dde = 2.0f * we_[i + 3] * de_eta[i] + we_[i + 6] * e_eta[i];
            uo_e[i] = -0.5f / (re[i] * J[i]) * dV_dde;
        }
        const float ue[3] = {
            cor[0] + uo_e[0] - J[0] * deta_hat_.x,
            cor[1] + uo_e[1] - J[1] * deta_hat_.y,
            cor[2] + uo_e[2] - J[2] * deta_hat_.z
        };

        // Cập nhật trọng số Rotational Critic NN (Eq. 54-56)
        constexpr float beta_e1 = 0.05f;
        constexpr float beta_e2 = 0.04f;
        for (int i = 0; i < 3; ++i) {
            const float zi  = e_eta[i];
            const float dzi = de_eta[i];
            const float dz_plus_gu = (-cor[i] + uo_e[i]) / J[i];
            const float grad_i[3][2] = {
                {2.0f * zi, 0.0f},
                {0.0f,      2.0f * dzi},
                {dzi,       zi}
            };
            const int idxs[3] = {i, i + 3, i + 6};
            float gamma_i[3]{};
            float vdot_i = 0.0f;
            float gamma_n2 = 0.0f;
            for (int a = 0; a < 3; ++a) {
                gamma_i[a] = grad_i[a][0] * dzi + grad_i[a][1] * dz_plus_gu;
                vdot_i += we_[idxs[a]] * gamma_i[a];
                gamma_n2 += gamma_i[a] * gamma_i[a];
            }
            const float r_cost = qe[i] * zi * zi + qe[i + 3] * dzi * dzi + re[i] * uo_e[i] * uo_e[i];
            const float eH = vdot_i + r_cost;
            const float zeta = (zi * dzi + dzi * dz_plus_gu < 0.0f) ? 0.0f : 1.0f;
            const float gtw = 2.0f * we_[i + 3] * dzi + we_[i + 6] * zi;
            const float scaled = 0.5f * zeta / (J[i] * J[i] * re[i]) * gtw;
            const float stab[3] = {0.0f, grad_i[1][1] * scaled, grad_i[2][1] * scaled};
            const float denom = (1.0f + 0.15f * gamma_n2) * (1.0f + 0.15f * gamma_n2);
            for (int a = 0; a < 3; ++a) {
                const int j = idxs[a];
                const float dW = -beta_e1 * gamma_i[a] * eH / denom + beta_e2 * stab[a];
                we_[j] = DroneMath::clamp(we_[j] + dW * dt, 0.90f * we_init_[j], 1.45f * we_init_[j]);
            }
        }

        // 5. Motor Mixer + Slew Rate Limiter chuẩn X500
        const float thrust_norm = DroneMath::clamp(uT / MAX_TOTAL_THRUST_N, 0.10f, 0.88f);
        const float roll_norm   = DroneMath::clamp(ue[0] / MIXER_ROLL_SCALE_NM,  -0.30f, 0.30f);
        const float pitch_norm  = DroneMath::clamp(ue[1] / MIXER_PITCH_SCALE_NM, -0.30f, 0.30f);
        const float yaw_norm    = DroneMath::clamp(ue[2] / MIXER_YAW_SCALE_NM,   -0.25f, 0.25f);

        std::array<float, 4> u_mix = {
            thrust_norm - roll_norm - pitch_norm - yaw_norm,
            thrust_norm + roll_norm + pitch_norm - yaw_norm,
            thrust_norm + roll_norm - pitch_norm + yaw_norm,
            thrust_norm - roll_norm + pitch_norm + yaw_norm
        };
        float max_u = *std::max_element(u_mix.begin(), u_mix.end());
        if (max_u > 1.0f) for (auto& v : u_mix) v -= (max_u - 1.0f);
        float min_u = *std::min_element(u_mix.begin(), u_mix.end());
        if (min_u < 0.0f) for (auto& v : u_mix) v += (-min_u);

        constexpr float max_step = 1500.0f;
        for (size_t i = 0; i < 4; ++i) {
            float target_w = 1000.0f * std::sqrt(DroneMath::clamp(u_mix[i], 0.0f, 1.0f));
            float dw = DroneMath::clamp(target_w - motor_speeds_[i], -max_step * dt, max_step * dt);
            motor_speeds_[i] = DroneMath::clamp(motor_speeds_[i] + dw, 0.0f, 1000.0f);
        }

        // 6. Cập nhật Translational DO & Rotational DO theo lực/mô-men THỰC từ motor_speeds_ + trễ 18ms
        constexpr float KT = 8.54858e-6f;
        const float w0s = motor_speeds_[0] * motor_speeds_[0];
        const float w1s = motor_speeds_[1] * motor_speeds_[1];
        const float w2s = motor_speeds_[2] * motor_speeds_[2];
        const float w3s = motor_speeds_[3] * motor_speeds_[3];
        const float uT_real    = KT * (w0s + w1s + w2s + w3s);
        const float tau_r_real = 0.174f * KT * (-w0s + w1s + w2s - w3s);
        const float tau_p_real = 0.174f * KT * (-w0s + w1s - w2s + w3s);
        const float tau_y_real = 0.016f * KT * (-w0s - w1s + w2s + w3s);

        const float cr = std::cos(st.roll), sr = std::sin(st.roll);
        const float cp = std::cos(st.pitch), sp = std::sin(st.pitch);
        const float up_real[3] = {
            (cy * sp * cr + sy * sr) * uT_real,
            (sy * sp * cr - cy * sr) * uT_real,
            (cp * cr) * uT_real
        };
        const float alpha_lag = std::min(1.0f, dt / 0.018f);
        up_eff_.x += (up_real[0] - up_eff_.x) * alpha_lag;
        up_eff_.y += (up_real[1] - up_eff_.y) * alpha_lag;
        up_eff_.z += (up_real[2] - up_eff_.z) * alpha_lag;

        ue_eff_.x += (tau_r_real - ue_eff_.x) * alpha_lag;
        ue_eff_.y += (tau_p_real - ue_eff_.y) * alpha_lag;
        ue_eff_.z += (tau_y_real - ue_eff_.z) * alpha_lag;

        constexpr float xi_p_gain = 1.6f;
        constexpr float xi_e_gain = 1.8f;
        if (st.z < 0.35f) {
            xi_p_   = {-st.vx_w * xi_p_gain, -st.vy_w * xi_p_gain, -st.vz_w * xi_p_gain};
            dp_hat_ = {};
            xi_eta_ = {-st.p * xi_e_gain, -st.q * xi_e_gain, -st.r * xi_e_gain};
            deta_hat_ = {};
        } else {
            const float ax_model = (up_eff_.x / MASS_KG);
            const float ay_model = (up_eff_.y / MASS_KG);
            const float az_model = (up_eff_.z / MASS_KG) - GRAVITY;

            const float dp_cur_x = xi_p_.x + xi_p_gain * st.vx_w;
            const float dp_cur_y = xi_p_.y + xi_p_gain * st.vy_w;
            const float dp_cur_z = xi_p_.z + xi_p_gain * st.vz_w;

            xi_p_.x += (-xi_p_gain * (dp_cur_x + ax_model)) * dt;
            xi_p_.y += (-xi_p_gain * (dp_cur_y + ay_model)) * dt;
            xi_p_.z += (-xi_p_gain * (dp_cur_z + az_model)) * dt;

            dp_hat_.x = DroneMath::clamp(xi_p_.x + xi_p_gain * st.vx_w, -3.5f, 3.5f);
            dp_hat_.y = DroneMath::clamp(xi_p_.y + xi_p_gain * st.vy_w, -3.5f, 3.5f);
            dp_hat_.z = DroneMath::clamp(xi_p_.z + xi_p_gain * st.vz_w, -3.5f, 3.5f);

            const float ar_model  = (-cor[0] + ue_eff_.x) / JX;
            const float ap_model  = (-cor[1] + ue_eff_.y) / JY;
            const float ayw_model = (-cor[2] + ue_eff_.z) / JZ;

            const float de_cur_x = xi_eta_.x + xi_e_gain * st.p;
            const float de_cur_y = xi_eta_.y + xi_e_gain * st.q;
            const float de_cur_z = xi_eta_.z + xi_e_gain * st.r;

            xi_eta_.x += (-xi_e_gain * (de_cur_x + ar_model)) * dt;
            xi_eta_.y += (-xi_e_gain * (de_cur_y + ap_model)) * dt;
            xi_eta_.z += (-xi_e_gain * (de_cur_z + ayw_model)) * dt;

            deta_hat_.x = DroneMath::clamp(xi_eta_.x + xi_e_gain * st.p, -4.0f, 4.0f);
            deta_hat_.y = DroneMath::clamp(xi_eta_.y + xi_e_gain * st.q, -4.0f, 4.0f);
            deta_hat_.z = DroneMath::clamp(xi_eta_.z + xi_e_gain * st.r, -2.5f, 2.5f);
        }

        return motor_speeds_;
    }

    const Vec3& get_eta_des() const { return eta_des_; }
    const Vec3& get_dp_hat() const { return dp_hat_; }
    const Vec3& get_deta_hat() const { return deta_hat_; }
    const std::array<float, 9>& get_wp() const { return wp_; }
    const std::array<float, 9>& get_we() const { return we_; }

private:
    int drone_idx_{0};
    std::array<float, 9> wp_init_{};
    std::array<float, 9> wp_{};
    std::array<float, 9> we_init_{};
    std::array<float, 9> we_{};
    Vec3 xi_p_{}, dp_hat_{};
    Vec3 xi_eta_{}, deta_hat_{};
    Vec3 up_eff_{0.0f, 0.0f, MASS_KG * GRAVITY};
    Vec3 ue_eff_{};
    Vec3 eta_des_{}, deta_des_{}, ddeta_des_{};
    bool do_init_{false};
    bool hgo_init_{false};
    std::array<float, 4> motor_speeds_{0.0f, 0.0f, 0.0f, 0.0f};
};

/**
 * @brief Bộ điều phối Đội hình phân tán 4 Drone (Distributed Consensus Formation từ a_4_drone.m)
 */
class DistributedFormationCoordinator {
public:
    DistributedFormationCoordinator() {
        reset();
    }

    void reset() {
        // Độ lệch đội hình kim cương chuẩn a_4_drone.m
        offsets_[0] = { 4.0f,  0.0f, 0.0f};
        offsets_[1] = { 0.0f,  4.0f, 0.0f};
        offsets_[2] = {-4.0f,  0.0f, 0.0f};
        offsets_[3] = { 0.0f, -4.0f, 0.0f};

        // Khởi tạo p_des_i tại vị trí xuất phát thực tế của 4 drone
        p_des_[0] = { 3.0f,  2.0f, 0.12f};
        p_des_[1] = {-2.0f,  3.0f, 0.12f};
        p_des_[2] = {-3.0f, -2.0f, 0.12f};
        p_des_[3] = { 2.0f, -3.0f, 0.12f};

        for (int k = 0; k < 4; ++k) {
            dp_des_[k] = {};
            ddp_des_[k] = {};
            smc_hgo_[k].reset(p_des_[k]);
            do_cl_[k].set_drone_index(k);
            do_cl_[k].reset(p_des_[k]);
        }
        leader_pos_ = {0.0f, 0.0f, 0.12f};
        leader_vel_ = {};
        sim_time_ = 0.0f;
    }

    void set_helical_mode(bool enable) { helical_mode_ = enable; }

    void sync_start_positions(const std::array<DroneState, 4>& st) {
        reset();
        for (int k = 0; k < 4; ++k) {
            p_des_[k] = {st[k].x, st[k].y, std::max(0.12f, st[k].z)};
            dp_des_[k] = {};
            ddp_des_[k] = {};
            smc_hgo_[k].reset(p_des_[k]);
            do_cl_[k].set_drone_index(k);
            do_cl_[k].reset(p_des_[k]);
        }
        leader_pos_ = {0.0f, 0.0f, std::max(0.12f, st[0].z)};
        leader_vel_ = {};
        sim_time_ = 0.0f;
    }

    void step_landing(float dt) {
        if (dt <= 0.0005f || dt > 0.1f) dt = 0.01f;
        sim_time_ += dt;
        for (int k = 0; k < 4; ++k) {
            p_des_[k].z = std::max(0.10f, p_des_[k].z - 0.60f * dt);
            dp_des_[k] = {0.0f, 0.0f, -0.60f};
            ddp_des_[k] = {};
        }
        leader_pos_.z = std::max(0.10f, leader_pos_.z - 0.60f * dt);
        leader_vel_ = {0.0f, 0.0f, -0.60f};
    }

    void step_consensus(float dt) {
        if (dt <= 0.0005f || dt > 0.1f) dt = 0.01f;
        sim_time_ += dt;

        // 1. Quỹ đạo Leader ảo p_0(t):
        if (helical_mode_) {
            // Quỹ đạo xoắn ốc 3D: 0..3.5s cất cánh thẳng lên Z=2.5m, sau đó bay xoắn ốc leo đều (giống Eq. 57)
            constexpr float z_base = 2.5f;
            if (sim_time_ < 3.5f) {
                float z_tk = 0.12f + (z_base - 0.12f) * (sim_time_ / 3.5f);
                float vz_tk = (z_base - 0.12f) / 3.5f;
                leader_pos_ = {0.0f, 0.0f, z_tk};
                leader_vel_ = {0.0f, 0.0f, vz_tk};
                for (int k = 0; k < 4; ++k) {
                    p_des_[k].z = z_tk; dp_des_[k].z = vz_tk;
                    dp_des_[k].x = dp_des_[k].y = 0.0f;
                    ddp_des_[k] = {};
                }
                return;
            } else {
                float t_orb = sim_time_ - 3.5f;
                constexpr float R = 4.0f, w = 0.15f, vz_h = 0.18f;
                leader_pos_ = {R * std::sin(w * t_orb), R * (std::cos(w * t_orb) - 1.0f), z_base + vz_h * t_orb};
                leader_vel_ = {R * w * std::cos(w * t_orb), -R * w * std::sin(w * t_orb), vz_h};
            }
        } else {
            // 0..4s: Cất cánh thẳng đứng tại chỗ lên Z=4.0m (chưa chạy đồng thuận ngang để tránh nghiêng trên mặt đất)
            // 4..10s: Lên Z=5.0m và xếp đội hình kim cương trên không
            // >=10s: Bay vòng tròn bán kính 4.0m
            constexpr float z_cruise = 5.0f;
            if (sim_time_ < 4.0f) {
                float z_takeoff = 0.12f + (4.0f - 0.12f) * (sim_time_ / 4.0f);
                float vz_takeoff = (4.0f - 0.12f) / 4.0f;
                leader_pos_ = {0.0f, 0.0f, z_takeoff};
                leader_vel_ = {0.0f, 0.0f, vz_takeoff};
                for (int k = 0; k < 4; ++k) {
                    p_des_[k].z   = z_takeoff;
                    dp_des_[k].z  = vz_takeoff;
                    ddp_des_[k].z = 0.0f;
                    dp_des_[k].x  = 0.0f;
                    dp_des_[k].y  = 0.0f;
                    ddp_des_[k].x = 0.0f;
                    ddp_des_[k].y = 0.0f;
                }
                return;
            } else if (sim_time_ < 10.0f) {
                float s = (sim_time_ - 4.0f) / 6.0f;
                leader_pos_ = {0.0f, 0.0f, 4.0f + (z_cruise - 4.0f) * s};
                leader_vel_ = {0.0f, 0.0f, (z_cruise - 4.0f) / 6.0f};
            } else {
                float t_orb = sim_time_ - 10.0f;
                constexpr float R = 4.0f;
                constexpr float w = 0.15f;
                leader_pos_ = {R * std::sin(w * t_orb), R * (std::cos(w * t_orb) - 1.0f), z_cruise};
                leader_vel_ = {R * w * std::cos(w * t_orb), -R * w * std::sin(w * t_orb), 0.0f};
            }
        }

        // 2. Đồng thuận phân tán đồ thị 4 Drone (a_4_drone.m lines 186-195, tích phân sub-step 2ms)
        constexpr float k1i = 0.8f;
        constexpr float k2i = 1.8f;
        constexpr float b[4] = {1.0f, 0.0f, 1.0f, 0.0f}; // Leader nối với Drone 1 và Drone 3

        const int substeps = std::max(1, static_cast<int>(std::ceil(dt / 0.002f)));
        const float dt_sub = dt / static_cast<float>(substeps);

        for (int s = 0; s < substeps; ++s) {
            std::array<Vec3, 4> next_dp_des{};
            std::array<Vec3, 4> cur_ddp_des{};

            for (int k = 0; k < 4; ++k) {
                int prev_n = (k + 3) % 4;
                int next_n = (k + 1) % 4;

                Vec3 rel_k = p_des_[k] - offsets_[k];
                Vec3 rel_p = p_des_[prev_n] - offsets_[prev_n];
                Vec3 rel_n = p_des_[next_n] - offsets_[next_n];

                Vec3 consensus_p = (rel_k - rel_n) + (rel_k - rel_p) + (rel_k - leader_pos_) * b[k];
                Vec3 consensus_v = (dp_des_[k] - dp_des_[next_n]) + (dp_des_[k] - dp_des_[prev_n]) + (dp_des_[k] - leader_vel_) * b[k];

                next_dp_des[k] = dp_des_[k] - consensus_p * k1i;
                cur_ddp_des[k] = consensus_v * (-k2i);
            }

            for (int k = 0; k < 4; ++k) {
                ddp_des_[k] = cur_ddp_des[k];
                dp_des_[k]  = dp_des_[k] + cur_ddp_des[k] * dt_sub;
                p_des_[k]   = p_des_[k]  + next_dp_des[k] * dt_sub;
            }
        }
    }

    std::array<float, 4> compute_drone_motors(int idx, const DroneState& st, float dt, bool armed = true) {
        return smc_hgo_[idx].update(st, p_des_[idx], dp_des_[idx], ddp_des_[idx], dt, armed);
    }

    std::array<float, 4> compute_drone_motors_docl(int idx, const DroneState& st, float dt, bool armed = true) {
        return do_cl_[idx].update(st, p_des_[idx], dp_des_[idx], ddp_des_[idx], dt, armed);
    }

    const SMCHGOController& get_smc_controller(int idx) const { return smc_hgo_[idx]; }
    const DOCriticFormationController& get_docl_controller(int idx) const { return do_cl_[idx]; }
    const Vec3& get_offset(int idx) const { return offsets_[idx]; }

    // Tính lệnh vận tốc (Body X/Y + World Z) để Drone 1 chạy HITL qua ESP32 thật bám p_des_[0]
    void compute_esp32_velocity_cmds(
        const DroneState& st0,
        float& out_cmd_vx_body,
        float& out_cmd_vy_body,
        float& out_cmd_vz_world
    ) const {
        const float kp_xy = 0.85f;
        const float kp_z  = 1.2f;
        const float vx_w = DroneMath::clamp(dp_des_[0].x + kp_xy * (p_des_[0].x - st0.x), -1.6f, 1.6f);
        const float vy_w = DroneMath::clamp(dp_des_[0].y + kp_xy * (p_des_[0].y - st0.y), -1.6f, 1.6f);
        out_cmd_vz_world = DroneMath::clamp(dp_des_[0].z + kp_z  * (p_des_[0].z - st0.z), -1.8f, 1.8f);

        const float cy = std::cos(st0.yaw);
        const float sy = std::sin(st0.yaw);
        out_cmd_vx_body =  cy * vx_w + sy * vy_w;
        out_cmd_vy_body = -sy * vx_w + cy * vy_w;
    }

    const Vec3& get_leader_pos() const { return leader_pos_; }
    const Vec3& get_p_des(int idx) const { return p_des_[idx]; }
    const Vec3& get_dp_des(int idx) const { return dp_des_[idx]; }
    float get_sim_time() const { return sim_time_; }

private:
    std::array<Vec3, 4> offsets_{};
    std::array<Vec3, 4> p_des_{};
    std::array<Vec3, 4> dp_des_{};
    std::array<Vec3, 4> ddp_des_{};
    std::array<SMCHGOController, 4> smc_hgo_{};
    std::array<DOCriticFormationController, 4> do_cl_{};
    Vec3 leader_pos_{};
    Vec3 leader_vel_{};
    float sim_time_{0.0f};
    bool helical_mode_{false};
};

} // namespace DroneFormation
