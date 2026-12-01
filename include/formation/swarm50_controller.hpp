#pragma once

#include <array>
#include <vector>
#include <cmath>
#include <algorithm>
#include "formation/formation_controller.hpp"

namespace DroneFormation {

enum class SwarmShape : int {
    GROUND_GRID = 0,
    DIAMOND     = 1,
    STAR        = 2,
    DRAGON      = 3,
    RING        = 4
};

inline const char* swarm_shape_name(SwarmShape s) {
    switch (s) {
        case SwarmShape::DIAMOND: return "KIM CUONG 3D";
        case SwarmShape::STAR:    return "NGOI SAO 5 CANH";
        case SwarmShape::DRAGON:  return "CON RONG 3D";
        case SwarmShape::RING:    return "VONG TRON THIEN HA";
        default:                  return "SAN BAI (STANDBY)";
    }
}

/**
 * @brief Mô hình động lực học 6-DOF chuẩn Quadrotor X500 (tốc độ động cơ 0..1000 rad/s)
 */
class Quadrotor6DOF {
public:
    static constexpr float M   = 2.064f;
    static constexpr float G   = 9.80f;
    static constexpr float JX  = 0.02167f;
    static constexpr float JY  = 0.02167f;
    static constexpr float JZ  = 0.04000f;
    static constexpr float KT  = 8.54858e-6f;
    static constexpr float KM  = 0.016f;
    static constexpr float ARM = 0.174f;

    void reset(const Vec3& pos) {
        st_ = {};
        st_.x = pos.x;
        st_.y = pos.y;
        st_.z = pos.z;
        w_.fill(0.0f);
    }

    void step(const std::array<float, 4>& w_cmd, float dt, float wind_x = 0.5f, float wind_y = 0.15f) {
        if (dt <= 0.0005f || dt > 0.05f) dt = 0.01f;
        const int sub = std::max(1, static_cast<int>(std::ceil(dt / 0.002f)));
        const float h = dt / static_cast<float>(sub);

        for (int s = 0; s < sub; ++s) {
            constexpr float tau_m = 0.018f;
            float a_m = std::min(1.0f, h / tau_m);
            std::array<float, 4> thrust{};
            for (int i = 0; i < 4; ++i) {
                float wc = DroneMath::clamp(w_cmd[i], 0.0f, 1000.0f);
                w_[i] += (wc - w_[i]) * a_m;
                thrust[i] = KT * w_[i] * w_[i];
            }

            const float f_t   = thrust[0] + thrust[1] + thrust[2] + thrust[3];
            const float tau_x = ARM * ((thrust[1] + thrust[2]) - (thrust[0] + thrust[3]));
            const float tau_y = ARM * ((thrust[1] + thrust[3]) - (thrust[0] + thrust[2]));
            const float tau_z = KM  * ((thrust[2] + thrust[3]) - (thrust[0] + thrust[1]));

            const float cr = std::cos(st_.roll),  sr = std::sin(st_.roll);
            const float cp = std::cos(st_.pitch), sp = std::sin(st_.pitch);
            const float cy = std::cos(st_.yaw),   sy = std::sin(st_.yaw);

            // R * [0, 0, f_t]^T trong World ENU (yaw=0 -> body +X = world +X)
            const float fx = f_t * (cy * sp * cr + sy * sr);
            const float fy = f_t * (sy * sp * cr - cy * sr);
            const float fz = f_t * (cp * cr);

            const float ax = fx / M - 0.16f * (st_.vx_w - wind_x);
            const float ay = fy / M - 0.16f * (st_.vy_w - wind_y);
            const float az = fz / M - G - 0.12f * st_.vz_w;

            st_.vx_w += ax * h;
            st_.vy_w += ay * h;
            st_.vz_w += az * h;
            st_.x += st_.vx_w * h;
            st_.y += st_.vy_w * h;
            st_.z += st_.vz_w * h;

            if (st_.z < 0.12f) {
                st_.z = 0.12f;
                if (st_.vz_w < 0.0f) st_.vz_w = 0.0f;
                st_.vx_w *= 0.85f;
                st_.vy_w *= 0.85f;
                st_.roll  *= 0.90f;
                st_.pitch *= 0.90f;
            }

            const float dp = (tau_x - (JZ - JY) * st_.q * st_.r) / JX - 0.10f * st_.p;
            const float dq = (tau_y - (JX - JZ) * st_.p * st_.r) / JY - 0.10f * st_.q;
            const float dr = (tau_z - (JY - JX) * st_.p * st_.q) / JZ - 0.10f * st_.r;
            st_.p = DroneMath::clamp(st_.p + dp * h, -10.0f, 10.0f);
            st_.q = DroneMath::clamp(st_.q + dq * h, -10.0f, 10.0f);
            st_.r = DroneMath::clamp(st_.r + dr * h, -6.0f, 6.0f);

            const float tan_p = std::tan(DroneMath::clamp(st_.pitch, -1.2f, 1.2f));
            const float sec_p = 1.0f / std::max(0.25f, std::abs(cp));
            const float d_roll  = st_.p + (st_.q * sr + st_.r * cr) * tan_p;
            const float d_pitch = st_.q * cr - st_.r * sr;
            const float d_yaw   = (st_.q * sr + st_.r * cr) * sec_p;

            st_.roll  = DroneMath::clamp(st_.roll + d_roll * h, -1.2f, 1.2f);
            st_.pitch = DroneMath::clamp(st_.pitch + d_pitch * h, -1.2f, 1.2f);
            st_.yaw   = DroneMath::normalize_angle(st_.yaw + d_yaw * h);
        }
    }

    const DroneState& state() const { return st_; }

private:
    DroneState st_{};
    std::array<float, 4> w_{0.0f, 0.0f, 0.0f, 0.0f};
};

/**
 * @brief Bộ điều phối Light Show 50 Drone (Kim cương / Ngôi sao / Con rồng 3D / Vòng tròn + ESP32 HITL)
 */
class Swarm50Coordinator {
public:
    static constexpr int N_DRONES = 50;

    Swarm50Coordinator() {
        init_grid_positions();
        reset_to_standby();
    }

    void init_grid_positions() {
        std::array<Vec3, N_DRONES> slots{};
        int idx = 0;
        for (int r = 0; r < 5; ++r) {
            for (int c = 0; c < 10; ++c) {
                slots[idx++] = {(r - 2) * 2.0f, (c - 4.5f) * 2.0f, 0.12f};
            }
        }
        // Đặt ô giữa (r=2, c=4) làm Drone 0 (x500_1 chạy ESP32)
        std::swap(slots[0], slots[24]);
        grid_slots_ = slots;
    }

    void reset_to_standby(const DroneState* drone0_override = nullptr) {
        for (int k = 0; k < N_DRONES; ++k) {
            phys_[k].reset(grid_slots_[k]);
            ctrl_[k].reset(grid_slots_[k]);
            p_cur_[k]   = grid_slots_[k];
            dp_cur_[k]  = {};
            ddp_cur_[k] = {};
            morph_start_[k] = grid_slots_[k];
            morph_goal_[k]  = grid_slots_[k];
            assign_[k] = k;
        }
        if (drone0_override) {
            p_cur_[0] = {drone0_override->x, drone0_override->y, std::max(0.12f, drone0_override->z)};
            morph_start_[0] = p_cur_[0];
            morph_goal_[0]  = p_cur_[0];
        }
        target_shape_ = SwarmShape::GROUND_GRID;
        morph_t_ = morph_dur_;
        anim_t_  = 0.0f;
        paused_  = false;
    }

    void set_paused(bool p) { paused_ = p; }
    bool is_paused() const { return paused_; }
    SwarmShape get_shape() const { return target_shape_; }
    float get_anim_time() const { return anim_t_; }
    const Vec3& get_p_des(int idx) const { return p_cur_[idx]; }
    const Vec3& get_dp_des(int idx) const { return dp_cur_[idx]; }
    const DroneState& get_drone_state(int idx) const { return phys_[idx].state(); }

    void start_landing(const DroneState& drone0_actual) {
        request_shape(SwarmShape::GROUND_GRID, drone0_actual);
    }

    void request_shape(SwarmShape next_shape, const DroneState& drone0_actual) {
        if (target_shape_ == SwarmShape::GROUND_GRID && next_shape != SwarmShape::GROUND_GRID) {
            p_cur_[0] = {drone0_actual.x, drone0_actual.y, std::max(0.12f, drone0_actual.z)};
        }
        target_shape_ = next_shape;
        auto goal_slots = compute_shape_slots(next_shape, anim_t_);

        // Gán drone 0 -> slot 0 (luôn an toàn độ cao < 9m cho ESP32)
        assign_[0] = 0;
        for (int k = 1; k < N_DRONES; ++k) assign_[k] = k;

        auto optimize_group = [&](int lo, int hi) {
            for (int pass = 0; pass < 4; ++pass) {
                bool improved = false;
                for (int i = lo; i < hi; ++i) {
                    for (int j = i + 1; j <= hi; ++j) {
                        const Vec3& pi = p_cur_[i];
                        const Vec3& pj = p_cur_[j];
                        const Vec3& gi = goal_slots[assign_[i]];
                        const Vec3& gj = goal_slots[assign_[j]];
                        auto d2 = [](const Vec3& a, const Vec3& b) {
                            float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
                            return dx * dx + dy * dy + dz * dz;
                        };
                        if (d2(pi, gj) + d2(pj, gi) + 1e-3f < d2(pi, gi) + d2(pj, gj)) {
                            std::swap(assign_[i], assign_[j]);
                            improved = true;
                        }
                    }
                }
                if (!improved) break;
            }
        };

        if (next_shape == SwarmShape::DRAGON) {
            // Giữ đúng nhóm màu: 1..11 (Đỏ = Đầu/Sừng/Râu), 12..37 (Vàng = Thân), 38..49 (Cyan = Vây/Đuôi)
            optimize_group(1, 11);
            optimize_group(12, 37);
            optimize_group(38, 49);
        } else {
            optimize_group(1, 49);
        }

        float max_dist = 0.0f;
        for (int k = 0; k < N_DRONES; ++k) {
            morph_start_[k] = p_cur_[k];
            morph_goal_[k]  = goal_slots[assign_[k]];
            Vec3 d = morph_goal_[k] - morph_start_[k];
            max_dist = std::max(max_dist, std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z));
        }
        morph_dur_ = DroneMath::clamp(max_dist / 3.4f, (next_shape == SwarmShape::GROUND_GRID) ? 6.5f : 4.5f, 7.5f);
        morph_t_ = 0.0f;
    }

    void step(float dt, const DroneState& drone0_actual) {
        if (dt <= 0.0005f || dt > 0.05f) dt = 0.01f;
        if (!paused_ && target_shape_ != SwarmShape::GROUND_GRID) {
            anim_t_ += dt;
        }
        morph_t_ = std::min(morph_dur_, morph_t_ + dt);

        float u = DroneMath::clamp(morph_t_ / morph_dur_, 0.0f, 1.0f);
        float s = u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
        float ds = (morph_t_ < morph_dur_) ? (30.0f * u * u * (1.0f - u) * (1.0f - u) / morph_dur_) : 0.0f;

        auto live_slots = compute_shape_slots(target_shape_, anim_t_);
        auto next_slots = compute_shape_slots(target_shape_, anim_t_ + 0.02f);

        for (int k = 0; k < N_DRONES; ++k) {
            Vec3 live_goal = live_slots[assign_[k]];
            Vec3 live_vel  = (!paused_ && target_shape_ != SwarmShape::GROUND_GRID)
                                 ? (next_slots[assign_[k]] - live_goal) * 50.0f
                                 : Vec3{};
            // Phân tầng độ cao 3D theo từng nhóm màu (Đỏ tầng trên, Vàng tầng giữa, Cyan tầng dưới) tránh va chạm chéo
            float morph_wave = std::sin(3.14159265f * u);
            float d_morph_wave = (morph_t_ < morph_dur_)
                                     ? (3.14159265f * std::cos(3.14159265f * u) / morph_dur_)
                                     : 0.0f;
            float layer_z = 0.0f;
            if (target_shape_ == SwarmShape::DRAGON) {
                float group_layer = 0.0f;
                if (k >= 1 && k <= 11)       group_layer = +2.8f;
                else if (k >= 38 && k <= 49) group_layer = -2.8f;
                layer_z = (k > 0) ? (group_layer + 0.55f * std::sin(2.399963f * static_cast<float>(k))) : 0.0f;
            } else if (target_shape_ != SwarmShape::GROUND_GRID) {
                layer_z = (k > 0) ? (1.50f * std::sin(2.399963f * static_cast<float>(k))) : 0.0f;
            }
            float goal_z  = live_goal.z + layer_z * morph_wave;
            if (target_shape_ != SwarmShape::GROUND_GRID) {
                goal_z = std::max(1.8f, goal_z);
            }
            Vec3 goal_layered{live_goal.x, live_goal.y, goal_z};

            p_cur_[k]   = morph_start_[k] * (1.0f - s) + goal_layered * s;
            Vec3 v_ref  = (goal_layered - morph_start_[k]) * ds + live_vel * s
                        + Vec3{0.0f, 0.0f, layer_z * d_morph_wave * s};
            if (target_shape_ == SwarmShape::GROUND_GRID) {
                // Hạ cánh kiểu Light Show thật: bay về đúng ô ngang (X,Y) trên cao trước, rồi mới đáp thẳng xuống
                float u_z = DroneMath::clamp((u - 0.50f) / 0.50f, 0.0f, 1.0f);
                float sz  = u_z * u_z * u_z * (10.0f + u_z * (-15.0f + 6.0f * u_z));
                float dsz = (u > 0.50f && morph_t_ < morph_dur_)
                                ? (30.0f * u_z * u_z * (1.0f - u_z) * (1.0f - u_z) / (0.50f * morph_dur_))
                                : 0.0f;
                p_cur_[k].z = morph_start_[k].z * (1.0f - sz) + live_goal.z * sz;
                v_ref.z     = (live_goal.z - morph_start_[k].z) * dsz;
            }
            Vec3 ddp_new = (v_ref - dp_cur_[k]) * (1.0f / std::max(dt, 0.005f));
            dp_cur_[k]  = v_ref;
            ddp_cur_[k] = {
                DroneMath::clamp(ddp_new.x, -2.5f, 2.5f),
                DroneMath::clamp(ddp_new.y, -2.5f, 2.5f),
                DroneMath::clamp(ddp_new.z, -2.5f, 2.5f)
            };
        }

        // APF Soft Collision Avoidance: Rào cản đẩy mạnh lúc chuyển hình (1.60m), hạ dần về 0.95m ở cuối pha
        float apf_fade = DroneMath::clamp((u - 0.75f) / 0.25f, 0.0f, 1.0f);
        float d_safe = 1.60f - 0.65f * apf_fade;
        std::array<Vec3, N_DRONES> cur_pos{};
        cur_pos[0] = {drone0_actual.x, drone0_actual.y, drone0_actual.z};
        for (int k = 1; k < N_DRONES; ++k) {
            const auto& st = phys_[k].state();
            cur_pos[k] = {st.x, st.y, st.z};
        }

        for (int k = 1; k < N_DRONES; ++k) {
            Vec3 p_cmd  = p_cur_[k];
            Vec3 dp_cmd = dp_cur_[k];
            if (cur_pos[k].z > 0.5f) {
                Vec3 rep{};
                for (int j = 0; j < N_DRONES; ++j) {
                    if (j == k) continue;
                    Vec3 diff = cur_pos[k] - cur_pos[j];
                    float dist = std::sqrt(diff.x * diff.x + diff.y * diff.y + diff.z * diff.z);
                    if (dist > 0.05f && dist < d_safe) {
                        float w = (d_safe - dist) / std::max(dist, 0.30f);
                        rep = rep + diff * ((2.1f * w) / dist);
                    }
                }
                float r_norm = std::sqrt(rep.x * rep.x + rep.y * rep.y + rep.z * rep.z);
                if (r_norm > 2.8f) rep = rep * (2.8f / r_norm);
                p_cmd  = p_cmd  + rep * 1.15f;
                dp_cmd = dp_cmd + rep * 0.85f;
            }

            if (target_shape_ == SwarmShape::GROUND_GRID && morph_t_ >= morph_dur_ - 0.1f && phys_[k].state().z < 0.25f) {
                phys_[k].step({0.0f, 0.0f, 0.0f, 0.0f}, dt);
            } else {
                auto motors = ctrl_[k].update(phys_[k].state(), p_cmd, dp_cmd, ddp_cur_[k], dt, true);
                phys_[k].step(motors, dt);
            }
        }
    }

    void compute_esp32_velocity_cmds(
        const DroneState& st0,
        float& out_cmd_vx_body,
        float& out_cmd_vy_body,
        float& out_cmd_vz_world
    ) const {
        const float kp_xy = 0.85f;
        const float kp_z  = 1.20f;
        const float vx_w = DroneMath::clamp(dp_cur_[0].x + kp_xy * (p_cur_[0].x - st0.x), -1.6f, 1.6f);
        const float vy_w = DroneMath::clamp(dp_cur_[0].y + kp_xy * (p_cur_[0].y - st0.y), -1.6f, 1.6f);
        out_cmd_vz_world = DroneMath::clamp(dp_cur_[0].z + kp_z  * (p_cur_[0].z - st0.z), -1.8f, 1.8f);

        const float cy = std::cos(st0.yaw);
        const float sy = std::sin(st0.yaw);
        out_cmd_vx_body =  cy * vx_w + sy * vy_w;
        out_cmd_vy_body = -sy * vx_w + cy * vy_w;
    }

private:
    static std::array<Vec3, N_DRONES> compute_shape_slots(SwarmShape shape, float t) {
        std::array<Vec3, N_DRONES> pts{};
        constexpr float PI = 3.1415926535f;

        if (shape == SwarmShape::GROUND_GRID) {
            int idx = 0;
            for (int r = 0; r < 5; ++r) {
                for (int c = 0; c < 10; ++c) {
                    pts[idx++] = {(r - 2) * 2.0f, (c - 4.5f) * 2.0f, 0.12f};
                }
            }
            std::swap(pts[0], pts[24]);
            return pts;
        }

        if (shape == SwarmShape::DIAMOND) {
            // Kim cương 3D rực rỡ: vành xích đạo 24 con (z=8m, R=10.5m) + chóp trên 13 con (z=13m) + chóp dưới 13 con (z=4.2m)
            float w = 0.16f * t;
            auto rot_xy = [&](Vec3 p) -> Vec3 {
                float cw = std::cos(w), sw = std::sin(w);
                return {cw * p.x - sw * p.y, sw * p.x + cw * p.y, p.z};
            };
            auto diamond_ring = [&](int n, float R, float z) {
                std::vector<Vec3> out;
                for (int i = 0; i < n; ++i) {
                    float a = 2.0f * PI * static_cast<float>(i) / static_cast<float>(n);
                    // Đường thoi 4 cạnh: r(a) tỉ lệ theo |cos(a)| + |sin(a)|
                    float l1 = std::max(0.35f, std::abs(std::cos(a)) + std::abs(std::sin(a)));
                    float rr = R / l1;
                    out.push_back(rot_xy({rr * std::cos(a), rr * std::sin(a), z}));
                }
                return out;
            };
            auto r_mid = diamond_ring(24, 11.0f, 8.0f);
            auto r_up  = diamond_ring(12, 5.2f, 10.6f);
            auto r_dn  = diamond_ring(12, 5.2f, 5.4f);
            int idx = 0;
            for (const auto& p : r_mid) pts[idx++] = p;      // 0..23 (slot 0 tại z=8.0m an toàn cho ESP32)
            for (const auto& p : r_up)  pts[idx++] = p;      // 24..35
            pts[idx++] = {0.0f, 0.0f, 13.0f};                // 36 đỉnh trên
            for (const auto& p : r_dn)  pts[idx++] = p;      // 37..48
            pts[idx++] = {0.0f, 0.0f, 3.6f};                 // 49 đỉnh dưới
            return pts;
        }

        if (shape == SwarmShape::STAR) {
            // Ngôi sao 5 cánh nghiêng nhẹ hướng về camera (-X), toàn bộ đỉnh có z trong [5.8m, 8.6m] an toàn cho ESP32
            float w = 0.12f * t;
            constexpr float R_out = 12.0f, R_in = 4.6f;
            std::array<Vec3, 10> vtx{};
            for (int i = 0; i < 10; ++i) {
                float a = 2.0f * PI * static_cast<float>(i) / 10.0f + w;
                float r = (i % 2 == 0) ? R_out : R_in;
                float vx = r * std::cos(a);
                float vy = r * std::sin(a);
                vtx[i] = {vx * 0.94f, vy, 7.2f + vx * 0.115f};
            }
            int idx = 0;
            for (int edge = 0; edge < 10; ++edge) {
                Vec3 a = vtx[edge];
                Vec3 b = vtx[(edge + 1) % 10];
                for (int s = 0; s < 5; ++s) {
                    float f = static_cast<float>(s) / 5.0f;
                    pts[idx++] = a * (1.0f - f) + b * f;
                }
            }
            return pts;
        }

        if (shape == SwarmShape::DRAGON) {
            // Con Rồng Á Đông 3D đối xứng quanh sân (mọi điểm cách nhau >= 1.45m, uốn lượn uyển chuyển)
            float phase_z = 0.70f * t;
            float phase_x = 0.22f * t;
            // Slots 0..11: Đầu Rồng (màu Đỏ + Drone 0 tại trán rồng z ~ 8.6m)
            pts[0]  = { 1.4f,  11.8f, 8.6f};                              // Trán rồng (Drone 1 ESP32)
            pts[1]  = { 2.2f,  13.8f, 8.3f + 0.35f * std::sin(phase_z)};  // Mũi trên
            pts[2]  = { 3.0f,  15.6f, 8.8f + 0.35f * std::sin(phase_z)};  // Chóp mõm
            pts[3]  = { 2.1f,  13.6f, 6.4f};                              // Hàm dưới
            pts[4]  = { 2.9f,  15.3f, 6.1f};                              // Cằm há miệng
            pts[5]  = {-0.1f,  12.7f, 9.9f};                              // Mày trái
            pts[6]  = { 2.9f,  12.7f, 9.9f};                              // Mày phải
            pts[7]  = {-1.8f,  10.3f, 11.6f};                             // Sừng trái
            pts[8]  = { 4.4f,  10.3f, 11.6f};                             // Sừng phải
            pts[9]  = {-3.2f,   8.9f, 13.2f};                             // Ngọn sừng trái
            pts[10] = { 5.8f,   8.9f, 13.2f};                             // Ngọn sừng phải
            pts[11] = { 4.8f,  15.0f, 7.6f + 0.45f * std::cos(phase_z)};  // Râu rồng uốn lượn

            // Slots 12..31 (20 drone Vàng): Thân rồng uốn sóng chữ S cách đều >= 1.35m
            auto spine_pt = [&](float u) -> Vec3 {
                float y = 9.8f - 25.0f * u;
                float x = 5.2f * std::sin(2.0f * PI * u - phase_x);
                float z = 8.4f + 2.0f * std::sin(2.6f * PI * u - phase_z);
                return {x, y, z};
            };
            for (int i = 0; i < 20; ++i) {
                float u = static_cast<float>(i + 1) / 21.0f;
                pts[12 + i] = spine_pt(u);
            }
            // Slots 32..37 (6 drone Vàng): Đôi cánh rồng vươn rộng ở thân trước
            Vec3 w_base = spine_pt(0.32f);
            float w_flap = 0.8f * std::sin(phase_z);
            pts[32] = {w_base.x - 3.0f, w_base.y + 0.8f, w_base.z + 1.4f + w_flap};
            pts[33] = {w_base.x - 4.8f, w_base.y + 0.0f, w_base.z + 2.2f + w_flap};
            pts[34] = {w_base.x - 6.4f, w_base.y - 1.2f, w_base.z + 1.6f + w_flap};
            pts[35] = {w_base.x + 3.0f, w_base.y + 0.8f, w_base.z + 1.4f + w_flap};
            pts[36] = {w_base.x + 4.8f, w_base.y + 0.0f, w_base.z + 2.2f + w_flap};
            pts[37] = {w_base.x + 6.4f, w_base.y - 1.2f, w_base.z + 1.6f + w_flap};

            // Slots 38..49 (12 drone Cyan): 2 cặp vây/vuốt (8 drone) + chóp đuôi vẫy (4 drone)
            Vec3 f1 = spine_pt(0.20f), f2 = spine_pt(0.62f);
            float flap1 = 0.65f * std::sin(phase_z * 1.1f);
            float flap2 = 0.65f * std::cos(phase_z * 1.1f);
            pts[38] = {f1.x - 2.8f, f1.y + 0.4f, f1.z - 1.2f + flap1};
            pts[39] = {f1.x + 2.8f, f1.y + 0.4f, f1.z - 1.2f + flap1};
            pts[40] = {f1.x - 4.5f, f1.y - 0.6f, f1.z - 2.0f + flap1};
            pts[41] = {f1.x + 4.5f, f1.y - 0.6f, f1.z - 2.0f + flap1};

            pts[42] = {f2.x - 2.8f, f2.y + 0.4f, f2.z - 1.2f + flap2};
            pts[43] = {f2.x + 2.8f, f2.y + 0.4f, f2.z - 1.2f + flap2};
            pts[44] = {f2.x - 4.4f, f2.y - 0.6f, f2.z - 1.9f + flap2};
            pts[45] = {f2.x + 4.4f, f2.y - 0.6f, f2.z - 1.9f + flap2};

            for (int k = 0; k < 4; ++k) {
                float u = 1.02f + 0.07f * static_cast<float>(k + 1);
                pts[46 + k] = spine_pt(u);
            }
            return pts;
        }

        // SwarmShape::RING — Vòng tròn thiên hà 2 tầng xoay ngược chiều + gợn sóng (z luôn <= 8.8m)
        for (int i = 0; i < 30; ++i) {
            float a = 2.0f * PI * static_cast<float>(i) / 30.0f + 0.16f * t;
            pts[i] = {11.5f * std::cos(a), 11.5f * std::sin(a), 7.6f + 1.2f * std::sin(3.0f * a - t)};
        }
        for (int i = 0; i < 20; ++i) {
            float a = 2.0f * PI * static_cast<float>(i) / 20.0f - 0.20f * t;
            pts[30 + i] = {6.0f * std::cos(a), 6.0f * std::sin(a), 5.8f + 0.8f * std::cos(2.0f * a + t)};
        }
        return pts;
    }

    std::array<Vec3, N_DRONES> grid_slots_{};
    std::array<Quadrotor6DOF, N_DRONES> phys_{};
    std::array<SMCHGOController, N_DRONES> ctrl_{};
    std::array<Vec3, N_DRONES> p_cur_{};
    std::array<Vec3, N_DRONES> dp_cur_{};
    std::array<Vec3, N_DRONES> ddp_cur_{};
    std::array<Vec3, N_DRONES> morph_start_{};
    std::array<Vec3, N_DRONES> morph_goal_{};
    std::array<int, N_DRONES> assign_{};

    SwarmShape target_shape_{SwarmShape::GROUND_GRID};
    float morph_t_{4.5f};
    float morph_dur_{4.5f};
    float anim_t_{0.0f};
    bool paused_{false};
};

} // namespace DroneFormation
