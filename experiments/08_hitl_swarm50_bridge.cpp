/**
 * @file 08_hitl_swarm50_bridge.cpp
 * @brief Cầu nối Light Show 50 Drone (Kim cương / Ngôi sao / Con rồng 3D / Vòng tròn) + ESP32 HITL
 *
 * - Drone 1 (x500_1): Chạy vật lý ODE Gazebo + 4 cảm biến + mạch ESP32 thật qua UART 921600 baud (ITSMC).
 * - Drone 2..50 (x500_2..50): Chạy 49 mô hình 6-DOF X500 + SMC + HGO + Tránh va chạm APF trong C++ 100Hz,
 *   đẩy đồng bộ toàn đàn sang Gazebo ở 30Hz qua 1 gói duy nhất /world/default/set_pose_vector.
 */

#include <iostream>
#include <iomanip>
#include <fstream>
#include <chrono>
#include <thread>
#include <string>
#include <cstring>
#include <vector>
#include <array>
#include <mutex>
#include <atomic>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include <gz/transport/Node.hh>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/navsat.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/boolean.pb.h>

#include "comm/telemetry_packet.hpp"
#include "comm/mavlink_bridge.hpp"
#include "core/vehicle_state.hpp"
#include "estimation/state_estimator.hpp"
#include "formation/swarm50_controller.hpp"
#include "math/math_utils.hpp"

static volatile bool g_running = true;
static void sigint_handler(int) { g_running = false; }

struct TerminalRawGuard {
    bool active{false};
    struct termios orig{};
    TerminalRawGuard() {
        if (isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &orig) == 0) {
            struct termios raw = orig;
            raw.c_lflag &= ~(ICANON | ECHO);
            raw.c_cc[VMIN] = 0;
            raw.c_cc[VTIME] = 0;
            if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
                active = true;
            }
        }
    }
    ~TerminalRawGuard() {
        if (active) tcsetattr(STDIN_FILENO, TCSANOW, &orig);
    }
};

static char read_key_nonblocking() {
    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(STDIN_FILENO, &rfds);
    struct timeval tv{0, 0};
    if (select(STDIN_FILENO + 1, &rfds, nullptr, nullptr, &tv) > 0) {
        char ch = 0;
        if (read(STDIN_FILENO, &ch, 1) == 1) return ch;
    }
    return 0;
}

static int open_serial_port(const std::string& port_name, int baud_rate = B921600) {
    int fd = open(port_name.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd < 0) return -1;

    struct termios tty{};
    if (tcgetattr(fd, &tty) != 0) { close(fd); return -1; }

    cfmakeraw(&tty);
    cfsetispeed(&tty, baud_rate);
    cfsetospeed(&tty, baud_rate);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0;

    tcflush(fd, TCIFLUSH);
    if (tcsetattr(fd, TCSANOW, &tty) != 0) { close(fd); return -1; }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);

    int status = 0;
    if (ioctl(fd, TIOCMGET, &status) == 0) {
        status |= TIOCM_RTS;
        status &= ~TIOCM_DTR;
        ioctl(fd, TIOCMSET, &status);
        usleep(50000);

        status &= ~TIOCM_RTS;
        status &= ~TIOCM_DTR;
        ioctl(fd, TIOCMSET, &status);
        usleep(250000);
    }
    tcflush(fd, TCIOFLUSH);
    return fd;
}

static std::string auto_detect_serial_port() {
    const std::vector<std::string> candidates = {
        "/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyACM0", "/dev/ttyACM1"
    };
    for (const auto& p : candidates) {
        int fd = open(p.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd >= 0) { close(fd); return p; }
    }
    return "";
}

static ControlAlgoMode parse_algo_arg(const std::string& val) {
    if (val == "2" || val == "rl" || val == "RL" || val == "critic") return ALGO_RL_CRITIC;
    if (val == "3" || val == "pid" || val == "PID") return ALGO_PID;
    return ALGO_ITSMC;
}

enum class SwarmMode { STANDBY, FLYING, LANDING };

static std::mutex g_d1_mtx;
static DroneEstimation::StateEstimator g_d1_estimator;
static DroneFormation::DroneState g_d1_state;
static bool g_d1_connected{false};

static void sync_d1_from_estimator() {
    auto st = g_d1_estimator.get_state();
    std::lock_guard<std::mutex> lk(g_d1_mtx);
    g_d1_state.x     = st.x;
    g_d1_state.y     = st.y;
    g_d1_state.z     = st.z;
    g_d1_state.vx_w  = st.vx_world;
    g_d1_state.vy_w  = st.vy_world;
    g_d1_state.vz_w  = st.vz_world;
    g_d1_state.roll  = st.roll;
    g_d1_state.pitch = st.pitch;
    g_d1_state.yaw   = st.yaw;
    g_d1_state.p     = st.p;
    g_d1_state.q     = st.q;
    g_d1_state.r     = st.r;
    if (st.is_healthy()) g_d1_connected = true;
}

static void on_d1_world_odom(const gz::msgs::Odometry& msg) {
    float x = static_cast<float>(msg.pose().position().x());
    float y = static_cast<float>(msg.pose().position().y());
    float z = static_cast<float>(msg.pose().position().z());
    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
    DroneMath::quaternion_to_euler(
        msg.pose().orientation().w(), msg.pose().orientation().x(),
        msg.pose().orientation().y(), msg.pose().orientation().z(),
        roll, pitch, yaw);

    float vx_b = static_cast<float>(msg.twist().linear().x());
    float vy_b = static_cast<float>(msg.twist().linear().y());
    float vz_b = static_cast<float>(msg.twist().linear().z());
    float cr = std::cos(roll), sr = std::sin(roll);
    float cp = std::cos(pitch), sp = std::sin(pitch);
    float cy = std::cos(yaw), sy = std::sin(yaw);

    float vx_w = (cy * cp) * vx_b + (cy * sp * sr - sy * cr) * vy_b + (cy * sp * cr + sy * sr) * vz_b;
    float vy_w = (sy * cp) * vx_b + (sy * sp * sr + cy * cr) * vy_b + (sy * sp * cr - cy * sr) * vz_b;
    float vz_w = (-sp) * vx_b + (cp * sr) * vy_b + (cp * cr) * vz_b;

    std::lock_guard<std::mutex> lk(g_d1_mtx);
    g_d1_state.x = x; g_d1_state.y = y; g_d1_state.z = z;
    g_d1_state.vx_w = vx_w; g_d1_state.vy_w = vy_w; g_d1_state.vz_w = vz_w;
    g_d1_state.roll = roll; g_d1_state.pitch = pitch; g_d1_state.yaw = yaw;
    g_d1_state.p = static_cast<float>(msg.twist().angular().x());
    g_d1_state.q = static_cast<float>(msg.twist().angular().y());
    g_d1_state.r = static_cast<float>(msg.twist().angular().z());
    g_d1_connected = true;
}

int main(int argc, char** argv) {
    std::signal(SIGINT, sigint_handler);
    std::signal(SIGTERM, sigint_handler);
    TerminalRawGuard term_guard;

    ControlAlgoMode selected_algo = ALGO_ITSMC;
    std::string serial_port;
    bool use_esp32 = true;
    bool use_estimator = true;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--world-odom" || arg == "--no-estimator") {
            use_estimator = false;
        } else if (arg == "--no-esp32") {
            use_esp32 = false;
        } else if (arg == "--algo" && i + 1 < argc) {
            selected_algo = parse_algo_arg(argv[++i]);
        } else if (arg.rfind("--algo=", 0) == 0) {
            selected_algo = parse_algo_arg(arg.substr(7));
        } else if (arg.rfind("/dev/", 0) == 0) {
            serial_port = arg;
        }
    }

    int serial_fd = -1;
    if (use_esp32) {
        if (serial_port.empty()) serial_port = auto_detect_serial_port();
        if (!serial_port.empty()) serial_fd = open_serial_port(serial_port, B921600);
        if (serial_fd >= 0) {
            std::cout << "[✓] Drone 1 (x500_1) chạy HITL trên ESP32 qua " << serial_port << " @ 921600 baud" << std::endl;
        } else {
            std::cout << "[!] Không tìm thấy ESP32 Serial -> Chạy toàn bộ 50 Drone bằng C++ SMC+HGO!" << std::endl;
            use_esp32 = false;
        }
    } else {
        std::cout << "[★] Chạy mô phỏng Light Show 50 Drone thuần C++ (--no-esp32)" << std::endl;
    }

    std::cout << "[★] Drone 2..50: 49 mô hình 6-DOF X500 + SMC + HGO + Tránh va chạm APF (30Hz set_pose_vector)" << std::endl;

    gz::transport::Node gz_node;
    auto motor1_pub     = gz_node.Advertise<gz::msgs::Actuators>("/x500_1/command/motor_speed");
    auto motor1_pub_alt = gz_node.Advertise<gz::msgs::Actuators>("/model/x500_1/command/motor_speed");

    if (use_estimator) {
        g_d1_estimator.set_gps_origin(47.397971057728974, 8.546163739800146, 0.0);
        g_d1_estimator.set_mag_reference(6e-6f, 2.3e-5f, -4.2e-5f);
        std::string prefix = "/world/default/model/x500_1/link/base_link/sensor/";
        gz_node.Subscribe(prefix + "imu_sensor/imu", std::function<void(const gz::msgs::IMU&)>(
            [](const gz::msgs::IMU& msg) {
                double ts = msg.header().stamp().sec() + msg.header().stamp().nsec() * 1e-9;
                g_d1_estimator.on_imu(ts,
                    msg.angular_velocity().x(), msg.angular_velocity().y(), msg.angular_velocity().z(),
                    msg.linear_acceleration().x(), msg.linear_acceleration().y(), msg.linear_acceleration().z());
                sync_d1_from_estimator();
            }));
        gz_node.Subscribe(prefix + "navsat_sensor/navsat", std::function<void(const gz::msgs::NavSat&)>(
            [](const gz::msgs::NavSat& msg) {
                g_d1_estimator.on_gps(msg.latitude_deg(), msg.longitude_deg(), msg.altitude(),
                    msg.velocity_east(), msg.velocity_north(), msg.velocity_up());
                sync_d1_from_estimator();
            }));
        gz_node.Subscribe(prefix + "air_pressure_sensor/air_pressure", std::function<void(const gz::msgs::FluidPressure&)>(
            [](const gz::msgs::FluidPressure& msg) {
                g_d1_estimator.on_baro(static_cast<float>(msg.pressure()));
                sync_d1_from_estimator();
            }));
        gz_node.Subscribe(prefix + "magnetometer_sensor/magnetometer", std::function<void(const gz::msgs::Magnetometer&)>(
            [](const gz::msgs::Magnetometer& msg) {
                g_d1_estimator.on_mag(msg.field_tesla().x(), msg.field_tesla().y(), msg.field_tesla().z());
            }));
    } else {
        gz_node.Subscribe("/model/x500_1/odometry", std::function<void(const gz::msgs::Odometry&)>(on_d1_world_odom));
    }

    std::cout << "[*] Đang chờ kết nối Drone 1 (x500_1) từ Gazebo..." << std::endl;
    while (g_running) {
        {
            std::lock_guard<std::mutex> lk(g_d1_mtx);
            if (g_d1_connected) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!g_running) return 0;
    std::cout << "[✓] Đã kết nối thế giới 50 Drone từ Gazebo!" << std::endl;

    // MAVLink cho Drone 1 -> QGC
    DroneCore::VehicleState vstate1;
    DroneComm::MavlinkBridge mavlink_bridge;
    mavlink_bridge.init(&vstate1, "", 14550, 14540);

    // UDP Web Oscilloscope (9098)
    int osc_sock = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in osc_addr{};
    osc_addr.sin_family = AF_INET;
    osc_addr.sin_port = htons(9098);
    inet_pton(AF_INET, "127.0.0.1", &osc_addr.sin_addr);

    std::filesystem::create_directories("logs/swarm50/trajectory");
    std::filesystem::create_directories("DroneHITL/logs/swarm50/trajectory");
    std::string log_path = "logs/swarm50/trajectory/latest_swarm50.csv";
    std::ofstream log_file(log_path, std::ios::out | std::ios::trunc);
    log_file << "time_s,shape,x1,y1,z1,pd1_x,pd1_y,pd1_z,d2_x,d2_y,d2_z,d25_x,d25_y,d25_z,d50_x,d50_y,d50_z\n";

    DroneFormation::Swarm50Coordinator swarm;
    DroneFormation::SMCHGOController d1_fallback_ctrl;
    {
        std::lock_guard<std::mutex> lk(g_d1_mtx);
        swarm.reset_to_standby(&g_d1_state);
        d1_fallback_ctrl.reset({g_d1_state.x, g_d1_state.y, std::max(0.12f, g_d1_state.z)});
    }

    // Luồng nền 30Hz đẩy đồng bộ vị trí & góc nghiêng 49 Drone (x500_2..50) qua /world/default/set_pose_vector
    std::mutex pose_mtx;
    std::array<DroneFormation::DroneState, DroneFormation::Swarm50Coordinator::N_DRONES> pose_states{};
    for (int k = 1; k < DroneFormation::Swarm50Coordinator::N_DRONES; ++k) {
        pose_states[k] = swarm.get_drone_state(k);
    }
    std::atomic<bool> pose_dirty{true};
    std::atomic<bool> pose_thread_run{true};

    std::thread pose_pub_thread([&]() {
        gz::transport::Node rpc_node;
        while (pose_thread_run.load() && g_running) {
            if (pose_dirty.load()) {
                std::array<DroneFormation::DroneState, DroneFormation::Swarm50Coordinator::N_DRONES> snap;
                {
                    std::lock_guard<std::mutex> lk(pose_mtx);
                    snap = pose_states;
                }
                gz::msgs::Pose_V req;
                for (int k = 1; k < DroneFormation::Swarm50Coordinator::N_DRONES; ++k) {
                    const auto& s = snap[k];
                    auto* p = req.add_pose();
                    p->set_name("x500_" + std::to_string(k + 1));
                    p->mutable_position()->set_x(s.x);
                    p->mutable_position()->set_y(s.y);
                    p->mutable_position()->set_z(std::max(0.22, static_cast<double>(s.z)));

                    double cr = std::cos(s.roll * 0.5),  sr = std::sin(s.roll * 0.5);
                    double cp = std::cos(s.pitch * 0.5), sp = std::sin(s.pitch * 0.5);
                    double cy = std::cos(s.yaw * 0.5),   sy = std::sin(s.yaw * 0.5);
                    p->mutable_orientation()->set_w(cr * cp * cy + sr * sp * sy);
                    p->mutable_orientation()->set_x(sr * cp * cy - cr * sp * sy);
                    p->mutable_orientation()->set_y(cr * sp * cy + sr * cp * sy);
                    p->mutable_orientation()->set_z(cr * cp * sy - sr * sp * cy);
                }
                gz::msgs::Boolean rep;
                bool result = false;
                rpc_node.Request("/world/default/set_pose_vector", req, 150, rep, result);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(33)); // ~30Hz
        }
    });

    if (use_esp32 && serial_fd >= 0) {
        std::cout << "[*] Đang chờ ESP32 khởi động xong sau khi mở cổng Serial (1.5s)..." << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        tcflush(serial_fd, TCIOFLUSH);
    }

    std::cout << "\n[⏸ STANDBY] Cả 50 Drone đang nằm yên trên bãi đáp (gồm ESP32 tại tâm):\n"
              << "  [1] Kim cương 3D   [2] Ngôi sao 5 cánh   [3] Con rồng 3D uốn lượn\n"
              << "  [4] Vòng tròn      [p] Tạm dừng xoay     [0] Hạ cánh cả 50 Drone\n"
              << std::endl;

    std::vector<uint8_t> rx_buf;
    std::array<float, 4> esp_motors{0.0f, 0.0f, 0.0f, 0.0f};
    uint32_t esp_rx_count = 0;
    float last_esp_r = 0.0f, last_esp_p = 0.0f;
    float esp_virtual_alt = 0.12f;
    bool esp_virtual_alt_init = false;
    bool fallback_warned = false;

    SwarmMode mode = SwarmMode::STANDBY;
    float flight_elapsed = 0.0f;
    float landing_elapsed = 0.0f;

    auto t_start = std::chrono::steady_clock::now();
    auto last_loop_time = t_start;
    auto last_hud = t_start;
    auto last_osc = t_start;

    while (g_running) {
        auto now = std::chrono::steady_clock::now();
        float real_dt = std::clamp(std::chrono::duration<float>(now - last_loop_time).count(), 0.002f, 0.05f);
        last_loop_time = now;

        DroneFormation::DroneState cur_d1{};
        {
            std::lock_guard<std::mutex> lk(g_d1_mtx);
            cur_d1 = g_d1_state;
        }

        char key = read_key_nonblocking();
        auto trigger_shape = [&](DroneFormation::SwarmShape shape) {
            if (mode == SwarmMode::STANDBY) {
                swarm.reset_to_standby(&cur_d1);
                d1_fallback_ctrl.reset({cur_d1.x, cur_d1.y, std::max(0.12f, cur_d1.z)});
                esp_virtual_alt = cur_d1.z;
                esp_virtual_alt_init = false;
                fallback_warned = false;
                flight_elapsed = 0.0f;
            }
            mode = SwarmMode::FLYING;
            swarm.request_shape(shape, cur_d1);
            std::cout << "\n[✨ MORPH] Chuyển đội hình 50 Drone -> "
                      << DroneFormation::swarm_shape_name(shape) << "!" << std::endl;
        };

        if (key == '1') trigger_shape(DroneFormation::SwarmShape::DIAMOND);
        else if (key == '2') trigger_shape(DroneFormation::SwarmShape::STAR);
        else if (key == '3') trigger_shape(DroneFormation::SwarmShape::DRAGON);
        else if (key == '4') trigger_shape(DroneFormation::SwarmShape::RING);
        else if (key == 'p' || key == 'P') {
            swarm.set_paused(!swarm.is_paused());
            std::cout << "\n[⏯] " << (swarm.is_paused() ? "Tạm dừng chuyển động xoay/uốn lượn" : "Tiếp tục chuyển động đội hình") << std::endl;
        } else if (key == '0' && mode == SwarmMode::FLYING) {
            mode = SwarmMode::LANDING;
            landing_elapsed = 0.0f;
            swarm.start_landing(cur_d1);
            std::cout << "\n[🛬 LAND] Cả 50 Drone hạ cánh an toàn về bãi!" << std::endl;
        }

        if (mode != SwarmMode::STANDBY) {
            if (mode == SwarmMode::FLYING) flight_elapsed += 0.010f;
            else landing_elapsed += 0.010f;

            swarm.step(0.010f, cur_d1);
            {
                std::lock_guard<std::mutex> lk(pose_mtx);
                for (int k = 1; k < DroneFormation::Swarm50Coordinator::N_DRONES; ++k) {
                    pose_states[k] = swarm.get_drone_state(k);
                }
            }
            pose_dirty.store(true);
        } else {
            pose_dirty.store(false);
        }

        // Cập nhật MAVLink QGC cho Drone 1
        {
            float cy = std::cos(cur_d1.yaw), sy = std::sin(cur_d1.yaw);
            vstate1.pos_x.store(cur_d1.x);
            vstate1.pos_y.store(cur_d1.y);
            vstate1.altitude.store(cur_d1.z);
            vstate1.vx.store(cy * cur_d1.vx_w + sy * cur_d1.vy_w);
            vstate1.vy.store(-sy * cur_d1.vx_w + cy * cur_d1.vy_w);
            vstate1.vz.store(cur_d1.vz_w);
            vstate1.roll.store(cur_d1.roll);
            vstate1.pitch.store(cur_d1.pitch);
            vstate1.yaw.store(cur_d1.yaw);
            vstate1.p.store(cur_d1.p);
            vstate1.q.store(cur_d1.q);
            vstate1.r.store(cur_d1.r);
            vstate1.is_armed.store(mode != SwarmMode::STANDBY);
            vstate1.is_connected.store(true);
        }

        // Điều khiển Drone 1 (ESP32 HITL hoặc SMC+HGO dự phòng)
        std::array<float, 4> m1{0.0f, 0.0f, 0.0f, 0.0f};
        const auto& pd0  = swarm.get_p_des(0);
        const auto& dpd0 = swarm.get_dp_des(0);

        if (use_esp32 && serial_fd >= 0) {
            SensorPacket pkt{};
            pkt.header[0] = 0xAA;
            pkt.header[1] = 0x55;
            pkt.algo_mode = static_cast<uint8_t>(selected_algo);
            pkt.x = cur_d1.x; pkt.y = cur_d1.y; pkt.z = cur_d1.z;
            float cy = std::cos(cur_d1.yaw), sy = std::sin(cur_d1.yaw);
            pkt.vx =  cy * cur_d1.vx_w + sy * cur_d1.vy_w;
            pkt.vy = -sy * cur_d1.vx_w + cy * cur_d1.vy_w;
            pkt.vz = cur_d1.vz_w;
            pkt.roll = cur_d1.roll; pkt.pitch = cur_d1.pitch; pkt.yaw = cur_d1.yaw;
            pkt.p = cur_d1.p; pkt.q = cur_d1.q; pkt.r = cur_d1.r;
            pkt.cmd_yaw_rate = 0.0f;

            if (mode == SwarmMode::STANDBY) {
                pkt.flags = 0;
                pkt.cmd_vx = 0.0f; pkt.cmd_vy = 0.0f; pkt.cmd_alt_vel = 0.0f;
                esp_virtual_alt = cur_d1.z;
                esp_virtual_alt_init = false;
            } else if (mode == SwarmMode::LANDING) {
                pkt.flags = CTRL_FLAG_ARMED | CTRL_FLAG_LAND;
                float raw_vz = 0.0f;
                swarm.compute_esp32_velocity_cmds(cur_d1, pkt.cmd_vx, pkt.cmd_vy, raw_vz);
                if (cur_d1.z > 0.6f) {
                    pkt.flags |= CTRL_FLAG_DRIVING_X | CTRL_FLAG_DRIVING_Y;
                } else {
                    pkt.cmd_vx = 0.0f; pkt.cmd_vy = 0.0f;
                }
                pkt.cmd_alt_vel = -0.60f;
            } else {
                float raw_vz = 0.0f;
                swarm.compute_esp32_velocity_cmds(cur_d1, pkt.cmd_vx, pkt.cmd_vy, raw_vz);
                if (flight_elapsed < 0.25f) {
                    pkt.flags = 0;
                    pkt.cmd_vx = 0.0f; pkt.cmd_vy = 0.0f; pkt.cmd_alt_vel = 0.0f;
                    esp_virtual_alt = cur_d1.z;
                    esp_virtual_alt_init = false;
                } else if (flight_elapsed < 0.60f) {
                    pkt.flags = CTRL_FLAG_ARMED | CTRL_FLAG_ALT_ACTIVE | CTRL_FLAG_TAKEOFF;
                    pkt.cmd_vx = 0.0f; pkt.cmd_vy = 0.0f; pkt.cmd_alt_vel = 0.80f;
                    if (!esp_virtual_alt_init) {
                        esp_virtual_alt = std::max(cur_d1.z + 0.10f, 0.25f);
                        esp_virtual_alt_init = true;
                    } else {
                        esp_virtual_alt = std::min(2.0f, esp_virtual_alt + 0.80f * real_dt);
                    }
                } else {
                    pkt.flags = CTRL_FLAG_ARMED | CTRL_FLAG_ALT_ACTIVE;
                    float pd0_z_safe = std::min(pd0.z, 9.2f);
                    float cmd_vz_ff = DroneMath::clamp(dpd0.z + 1.8f * (pd0_z_safe - esp_virtual_alt), -1.8f, 1.8f);
                    esp_virtual_alt = DroneMath::clamp(esp_virtual_alt + cmd_vz_ff * real_dt, 0.05f, 9.5f);
                    float alt_trim = DroneMath::clamp(0.18f * (pd0_z_safe - cur_d1.z) - 0.12f * cur_d1.vz_w, -0.25f, 0.25f);
                    pkt.cmd_alt_vel = DroneMath::clamp(cmd_vz_ff + alt_trim, -2.0f, 2.0f);

                    if (flight_elapsed >= 1.5f && cur_d1.z >= 0.85f) {
                        pkt.flags |= CTRL_FLAG_DRIVING_X | CTRL_FLAG_DRIVING_Y;
                    } else {
                        pkt.cmd_vx = 0.0f; pkt.cmd_vy = 0.0f;
                    }
                }
            }

            pkt.checksum = compute_packet_checksum(reinterpret_cast<const uint8_t*>(&pkt) + 2, sizeof(SensorPacket) - 3);
            (void)write(serial_fd, &pkt, sizeof(SensorPacket));

            uint8_t tmp[256];
            ssize_t nr = 0;
            while ((nr = read(serial_fd, tmp, sizeof(tmp))) > 0) {
                rx_buf.insert(rx_buf.end(), tmp, tmp + nr);
            }
            while (rx_buf.size() >= sizeof(ActuatorPacket)) {
                if (rx_buf[0] == 0x55 && rx_buf[1] == 0xAA) {
                    ActuatorPacket ack{};
                    std::memcpy(&ack, rx_buf.data(), sizeof(ActuatorPacket));
                    if (compute_packet_checksum(reinterpret_cast<const uint8_t*>(&ack) + 2, sizeof(ActuatorPacket) - 3) == ack.checksum) {
                        esp_motors = {ack.w0, ack.w1, ack.w2, ack.w3};
                        last_esp_r = ack.target_roll_deg;
                        last_esp_p = ack.target_pitch_deg;
                        esp_rx_count++;
                        rx_buf.erase(rx_buf.begin(), rx_buf.begin() + sizeof(ActuatorPacket));
                    } else {
                        rx_buf.erase(rx_buf.begin());
                    }
                } else {
                    rx_buf.erase(rx_buf.begin());
                }
            }

            if (mode == SwarmMode::STANDBY) {
                m1 = {0.0f, 0.0f, 0.0f, 0.0f};
            } else if (esp_rx_count > 0) {
                m1 = esp_motors;
            } else if (flight_elapsed > 3.0f) {
                if (!fallback_warned) {
                    fallback_warned = true;
                    std::cout << "\n[!] Chưa nhận được ESP32 sau 3.0s -> Chuyển Drone 1 sang SMC+HGO dự phòng!" << std::endl;
                }
                m1 = d1_fallback_ctrl.update(cur_d1, pd0, dpd0, {}, 0.010f, true);
            } else {
                m1 = {200.0f, 200.0f, 200.0f, 200.0f};
            }
        } else if (mode != SwarmMode::STANDBY) {
            if (mode == SwarmMode::LANDING && cur_d1.z < 0.25f && landing_elapsed > 3.0f) {
                m1 = {0.0f, 0.0f, 0.0f, 0.0f};
            } else {
                m1 = d1_fallback_ctrl.update(cur_d1, pd0, dpd0, {}, 0.010f, true);
            }
        }

        gz::msgs::Actuators m1_msg;
        for (int i = 0; i < 4; ++i) m1_msg.add_velocity(m1[i]);
        motor1_pub.Publish(m1_msg);
        motor1_pub_alt.Publish(m1_msg);

        if (mode == SwarmMode::LANDING && landing_elapsed >= 4.2f) {
            bool all_down = (cur_d1.z < 0.30f);
            for (int k = 1; k < DroneFormation::Swarm50Coordinator::N_DRONES && all_down; ++k) {
                if (swarm.get_drone_state(k).z >= 0.30f) all_down = false;
            }
            if (all_down) {
                mode = SwarmMode::STANDBY;
                std::cout << "\n[✓] Cả 50 Drone đã hạ cánh về bãi (STANDBY). Nhấn [1/2/3/4] để bay lại." << std::endl;
            }
        }

        if (mode != SwarmMode::STANDBY) {
            const auto& d2  = swarm.get_drone_state(1);
            const auto& d25 = swarm.get_drone_state(24);
            const auto& d50 = swarm.get_drone_state(49);
            log_file << std::fixed << std::setprecision(3)
                     << flight_elapsed << "," << static_cast<int>(swarm.get_shape()) << ","
                     << cur_d1.x << "," << cur_d1.y << "," << cur_d1.z << ","
                     << pd0.x << "," << pd0.y << "," << pd0.z << ","
                     << d2.x << "," << d2.y << "," << d2.z << ","
                     << d25.x << "," << d25.y << "," << d25.z << ","
                     << d50.x << "," << d50.y << "," << d50.z << "\n";
        }

        const char* mode_str = (mode == SwarmMode::STANDBY) ? "STANDBY"
                             : (mode == SwarmMode::LANDING) ? "LANDING"
                                                            : DroneFormation::swarm_shape_name(swarm.get_shape());

        if (osc_sock >= 0 && std::chrono::duration<double>(now - last_osc).count() >= 0.020) {
            last_osc = now;
            char jbuf[512];
            int n = snprintf(jbuf, sizeof(jbuf),
                "{\"t\":%.2f,\"r\":%.2f,\"p\":%.2f,\"y\":%.2f,\"tr\":%.2f,\"tp\":%.2f,"
                "\"z\":%.3f,\"tz\":%.2f,\"vz\":%.2f,\"vx\":%.2f,\"vy\":%.2f,"
                "\"w\":[%.1f,%.1f,%.1f,%.1f],\"arm\":%d,\"land\":%d,\"algo\":\"50-Drone Swarm\",\"status\":\"%s\"}",
                flight_elapsed,
                DroneMath::rad2deg(cur_d1.roll), DroneMath::rad2deg(cur_d1.pitch), DroneMath::rad2deg(cur_d1.yaw),
                last_esp_r, last_esp_p, cur_d1.z, pd0.z, cur_d1.vz_w, cur_d1.vx_w, cur_d1.vy_w,
                m1[0], m1[1], m1[2], m1[3],
                (mode != SwarmMode::STANDBY) ? 1 : 0,
                (mode == SwarmMode::LANDING) ? 1 : 0,
                mode_str);
            if (n > 0) sendto(osc_sock, jbuf, n, 0, (sockaddr*)&osc_addr, sizeof(osc_addr));
        }

        if (std::chrono::duration<double>(now - last_hud).count() >= 0.18) {
            last_hud = now;
            const auto& d25 = swarm.get_drone_state(24);
            const auto& d50 = swarm.get_drone_state(49);
            std::cout << "\r[🐉 50-SWARM: " << mode_str << " t=" << std::fixed << std::setprecision(1) << flight_elapsed
                      << "s | ESP_Rx=" << esp_rx_count << " w1=" << static_cast<int>(m1[0]) << "] "
                      << "D1(" << cur_d1.x << "," << cur_d1.y << "," << cur_d1.z << ") "
                      << "D25(" << d25.x << "," << d25.y << "," << d25.z << ") "
                      << "D50(" << d50.x << "," << d50.y << "," << d50.z << ")   " << std::flush;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    pose_thread_run.store(false);
    if (pose_pub_thread.joinable()) pose_pub_thread.join();

    log_file.close();
    try {
        std::filesystem::copy_file(log_path, "DroneHITL/logs/swarm50/trajectory/latest_swarm50.csv",
                                   std::filesystem::copy_options::overwrite_existing);
    } catch (...) {}

    mavlink_bridge.shutdown();
    gz::msgs::Actuators stop_msg;
    for (int i = 0; i < 4; ++i) stop_msg.add_velocity(0.0f);
    motor1_pub.Publish(stop_msg);
    motor1_pub_alt.Publish(stop_msg);

    if (osc_sock >= 0) close(osc_sock);
    if (serial_fd >= 0) close(serial_fd);
    std::cout << "\n[✓] Đã lưu log Show 50 Drone tại: " << log_path << std::endl;
    return 0;
}
