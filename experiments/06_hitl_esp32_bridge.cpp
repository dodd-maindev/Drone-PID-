/**
 * @file 06_hitl_esp32_bridge.cpp
 * @brief Chương trình Cầu nối Phần cứng trong vòng lặp (Hardware-In-The-Loop - HITL Gateway)
 * 
 * Vai trò:
 * 1. Chạy trên máy tính (Linux / WSL2): Nhận lệnh lái từ Tay cầm Xbox 360 / Bàn phím và dữ liệu Odometry từ Gazebo Sim.
 * 2. Đóng gói SensorPacket (68 bytes) gửi sang ESP32 qua cáp USB Serial 921600 baud ở tần số 100-200Hz.
 * 3. Đọc ActuatorPacket (28 bytes) từ ESP32 trả về, bơm vào topic /x500/command/motor_speed của Gazebo Sim.
 * 4. Hiển thị HUD giám sát thời gian thực: Tần số truyền nhận, độ trễ vi điều khiển, góc nghiêng và trạng thái.
 */

#include <iostream>
#include <iomanip>
#include <chrono>
#include <thread>
#include <string>
#include <cstring>
#include <vector>
#include <cmath>
#include <mutex>
#include <fstream>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include <gz/transport/Node.hh>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/navsat.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/gui_camera.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/cameratrack.pb.h>

#include "comm/telemetry_packet.hpp"
#include "comm/mavlink_bridge.hpp"
#include "core/vehicle_state.hpp"
#include "math/math_utils.hpp"
#include "sound/drone_sound.hpp"
#include "control/waypoint_navigator.hpp"
#include "utils/data_logger.hpp"
#include "estimation/state_estimator.hpp"
#include "../firmware_esp32/flight_config.h"
#include "../firmware_esp32/itsmc_controller.hpp"
#include "../firmware_esp32/rl_critic_controller.hpp"
#include "controllers/position_controller.hpp"
#include "controllers/altitude_controller.hpp"
#include "controllers/motor_mixer.hpp"

// Cấu trúc gói tin UDP truyền từ Tay cầm Xbox 360
#pragma pack(push, 1)
struct XboxUdpPacket {
    uint32_t magic;          // 0x58424F58 ('XBOX')
    uint16_t buttons;        // wButtons bitmask
    uint8_t left_trigger;    // bLeftTrigger
    uint8_t right_trigger;   // bRightTrigger
    int16_t thumb_lx;        // Con lăn trái trục ngang
    int16_t thumb_ly;        // Con lăn trái trục đứng (Độ cao)
    int16_t thumb_rx;        // Con lăn phải trục ngang (Trái / Phải)
    int16_t thumb_ry;        // Con lăn phải trục đứng (Tiến / Lùi)
    uint8_t is_connected;    // 1: Đã kết nối, 0: Ngắt kết nối
};
#pragma pack(pop)

// Mã phím chuẩn XInput Xbox 360
constexpr uint16_t XBOX_BTN_DPAD_UP    = 0x0001;
constexpr uint16_t XBOX_BTN_DPAD_DOWN  = 0x0002;
constexpr uint16_t XBOX_BTN_DPAD_LEFT  = 0x0004;
constexpr uint16_t XBOX_BTN_DPAD_RIGHT = 0x0008;
constexpr uint16_t XBOX_BTN_START      = 0x0010;
constexpr uint16_t XBOX_BTN_BACK       = 0x0020;
constexpr uint16_t XBOX_BTN_LTHUMB     = 0x0040;
constexpr uint16_t XBOX_BTN_RTHUMB     = 0x0080;
constexpr uint16_t XBOX_BTN_LB         = 0x0100;
constexpr uint16_t XBOX_BTN_RB         = 0x0200;
constexpr uint16_t XBOX_BTN_A          = 0x1000;
constexpr uint16_t XBOX_BTN_B          = 0x2000;
constexpr uint16_t XBOX_BTN_X          = 0x4000;
constexpr uint16_t XBOX_BTN_Y          = 0x8000;

// Cấu hình bàn phím Non-blocking (tự bỏ qua an toàn khi chạy nền / không gắn TTY)
void set_nonblocking_terminal(bool enable) {
    if (!isatty(STDIN_FILENO) || tcgetpgrp(STDIN_FILENO) != getpgrp()) {
        return;
    }
    static struct termios oldt, newt;
    static bool saved = false;
    if (enable) {
        if (!saved) {
            if (tcgetattr(STDIN_FILENO, &oldt) != 0) return;
            saved = true;
        }
        newt = oldt;
        newt.c_lflag &= ~(ICANON | ECHO);
        tcsetattr(STDIN_FILENO, TCSANOW, &newt);
        fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK);
    } else if (saved) {
        tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    }
}

// Đọc phím thời gian thực (hỗ trợ phím mũi tên)
char read_key() {
    char latest_key = 0;
    char c = 0;
    while (read(STDIN_FILENO, &c, 1) > 0) {
        if (c == 27) {
            char seq[2] = {0, 0};
            int tries = 0;
            while (tries++ < 20 && read(STDIN_FILENO, &seq[0], 1) <= 0) usleep(100);
            tries = 0;
            while (tries++ < 20 && read(STDIN_FILENO, &seq[1], 1) <= 0) usleep(100);
            if (seq[0] == '[') {
                switch (seq[1]) {
                    case 'A': latest_key = 'U'; break; // Lên
                    case 'B': latest_key = 'N'; break; // Xuống
                    case 'C': latest_key = 'R'; break; // Phải
                    case 'D': latest_key = 'L'; break; // Trái
                    default: break;
                }
            }
        } else {
            latest_key = c;
        }
    }
    return latest_key;
}

// Cấu hình cổng Serial POSIX 921600 baud
int open_serial_port(const std::string& port_name, int baud_rate = B921600) {
    int fd = open(port_name.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd < 0) {
        return -1;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd, &tty) != 0) {
        close(fd);
        return -1;
    }

    cfmakeraw(&tty);
    cfsetispeed(&tty, baud_rate);
    cfsetospeed(&tty, baud_rate);

    tty.c_cflag |= (CLOCAL | CREAD); // Cho phép nhận dữ liệu
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;              // 8 data bits
    tty.c_cflag &= ~PARENB;          // No parity
    tty.c_cflag &= ~CSTOPB;          // 1 stop bit
    tty.c_cflag &= ~CRTSCTS;         // No hardware flow control

    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0; // Non-blocking read

    tcflush(fd, TCIFLUSH);
    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        close(fd);
        return -1;
    }

    // Ép cờ O_NONBLOCK để write() và read() không bao giờ block luồng chính
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);

    // Reset ESP32 một cách an toàn và giải phóng khỏi chế độ Bootloader/Reset (DTR/RTS):
    int status = 0;
    if (ioctl(fd, TIOCMGET, &status) == 0) {
        // 1. Kéo RTS lên cao (EN xuống thấp = Reset)
        status |= TIOCM_RTS;
        status &= ~TIOCM_DTR;
        ioctl(fd, TIOCMSET, &status);
        usleep(50000); // 50ms xung reset

        // 2. Hạ cả RTS và DTR (EN lên cao, IO0 lên cao = Chế độ chạy bình thường)
        status &= ~TIOCM_RTS;
        status &= ~TIOCM_DTR;
        ioctl(fd, TIOCMSET, &status);
        usleep(250000); // 250ms cho ESP32 khởi động vào firmware
    }

    tcflush(fd, TCIOFLUSH);

    return fd;
}

// Mở UDP socket non-blocking nhận dữ liệu từ Tay cầm
int create_udp_receiver_socket(int port = 9099) {
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return -1;

    fcntl(sock, F_SETFL, fcntl(sock, F_GETFL, 0) | O_NONBLOCK);

    int opt = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(port);

    if (bind(sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        close(sock);
        return -1;
    }
    return sock;
}

// Lấy IP của WSL2
std::string get_wsl_ip() {
    // 1. Thử lấy IP eth0 trước (chính xác nhất trong WSL2)
    FILE* fp = popen("ip -4 addr show eth0 2>/dev/null | grep -oP '(?<=inet\\s)\\d+(\\.\\d+){3}' | head -n1", "r");
    char buf[128];
    if (fp) {
        if (fgets(buf, sizeof(buf), fp)) {
            char* token = strtok(buf, " \t\r\n");
            if (token && strlen(token) > 6) {
                pclose(fp);
                return token;
            }
        }
        pclose(fp);
    }
    // 2. Fallback sang hostname -I (bỏ qua docker bridge 172.17)
    fp = popen("hostname -I 2>/dev/null", "r");
    if (!fp) return "127.0.0.1";
    std::string ip = "127.0.0.1";
    if (fgets(buf, sizeof(buf), fp)) {
        char* token = strtok(buf, " \t\r\n");
        while (token) {
            if (strncmp(token, "172.17.", 7) != 0) {
                ip = token;
                break;
            }
            token = strtok(NULL, " \t\r\n");
        }
    }
    pclose(fp);
    return ip;
}

// Tìm đường dẫn file thực thi XboxBridge.exe tự động theo vị trí binary
std::string find_xbox_bridge_exe() {
    char self_buf[1024];
    ssize_t len = readlink("/proc/self/exe", self_buf, sizeof(self_buf) - 1);
    if (len > 0) {
        self_buf[len] = '\0';
        std::string self_path(self_buf);
        size_t last_slash = self_path.find_last_of('/');
        if (last_slash != std::string::npos) {
            std::string bin_dir = self_path.substr(0, last_slash);
            std::string c1 = bin_dir + "/XboxBridge.exe";
            if (access(c1.c_str(), R_OK) == 0) return c1;
            std::string c2 = bin_dir + "/../tools/xbox_bridge/XboxBridge.exe";
            if (access(c2.c_str(), R_OK) == 0) return c2;
            std::string c3 = bin_dir + "/../XboxBridge.exe";
            if (access(c3.c_str(), R_OK) == 0) return c3;
        }
    }

    const char* relatives[] = {
        "bin/XboxBridge.exe",
        "./XboxBridge.exe",
        "XboxBridge.exe",
        "tools/xbox_bridge/XboxBridge.exe",
        nullptr
    };
    for (int i = 0; relatives[i]; ++i) {
        if (access(relatives[i], R_OK) == 0) return relatives[i];
    }
    return "";
}

// Hệ thống ghi file log cho Cầu nối Drone HITL
static std::ofstream g_log_file;
static std::mutex g_log_mutex;

void init_logging() {
    g_log_file.open("hitl_bridge.log", std::ios::out | std::ios::trunc);
    if (g_log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        std::time_t t = std::chrono::system_clock::to_time_t(now);
        g_log_file << "============================================================\n";
        g_log_file << " DRONE HITL ESP32 BRIDGE - HỆ THỐNG GHI LOG SỰ KIỆN\n";
        g_log_file << " Khởi động lúc: " << std::ctime(&t);
        g_log_file << "============================================================\n" << std::flush;
    }
}

void log_event(const std::string& tag, const std::string& msg) {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    if (!g_log_file.is_open()) return;

    auto now = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
    std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm tm_buf;
    localtime_r(&t, &tm_buf);
    char time_str[32];
    std::strftime(time_str, sizeof(time_str), "%H:%M:%S", &tm_buf);

    g_log_file << "[" << time_str << "." << std::setfill('0') << std::setw(3) << ms.count() << "] ["
               << tag << "] " << msg << "\n" << std::flush;
}

// Khởi chạy an toàn XboxBridge trên Windows (tránh lỗi UNC path của PowerShell trong WSL2)
bool is_xbox_bridge_running() {
    FILE* pfp = popen("powershell.exe -NoProfile -Command \"if (Get-Process -Name 'XboxBridge' -ErrorAction SilentlyContinue) { Write-Output 'RUNNING' } else { Write-Output 'STOPPED' }\" 2>/dev/null", "r");
    if (!pfp) return false;
    char pbuf[64];
    std::string res = "";
    if (fgets(pbuf, sizeof(pbuf), pfp)) {
        res = pbuf;
    }
    pclose(pfp);
    return (res.find("RUNNING") != std::string::npos);
}

// Khởi chạy an toàn XboxBridge trên Windows (tránh lỗi UNC path và không tắt nhầm tiến trình đang chạy)
bool launch_xbox_bridge_windows(const std::string& bridge_exe, const std::string& wsl_ip) {
    if (bridge_exe.empty()) {
        log_event("BRIDGE_LAUNCH", "Không tìm thấy file XboxBridge.exe");
        return false;
    }

    // Nếu tiến trình XboxBridge trên Windows đã đang chạy sẵn (ví dụ được bật từ run.sh), giữ nguyên không tắt!
    if (is_xbox_bridge_running()) {
        log_event("BRIDGE_LAUNCH", "XboxBridge.exe đã đang chạy sẵn trên Windows. Tiếp tục sử dụng.");
        std::cout << "[✓] Cầu nối Tay Cầm Xbox trên Windows đã đang chạy sẵn!" << std::endl;
        std::cout << "    [ℹ] Cửa sổ console Xbox hiển thị trên màn hình Windows | Log: C:\\DroneHITL\\XboxBridge.log" << std::endl;
        return true;
    }

    log_event("BRIDGE_LAUNCH", "Khởi chạy mới XboxBridge từ: " + bridge_exe + " (Target WSL: " + wsl_ip + ":9099)");

    // Sao chép sang Windows C:\DroneHITL\XboxBridge.exe vì Windows không cho chạy .exe trực tiếp từ UNC share (\\wsl.localhost)
    if (access("/mnt/c", F_OK) == 0) {
        system("mkdir -p /mnt/c/DroneHITL 2>/dev/null");
        std::string cp_cmd = "cp -f \"" + bridge_exe + "\" /mnt/c/DroneHITL/XboxBridge.exe 2>/dev/null";
        system(cp_cmd.c_str());
        log_event("BRIDGE_LAUNCH", "Đã sao chép XboxBridge.exe vào /mnt/c/DroneHITL/XboxBridge.exe");
    }

    // Khởi chạy XboxBridge với CỬA SỔ HIỂN THỊ RÕ RÀNG để người dùng theo dõi log thời gian thực
    std::string ps_cmd = "powershell.exe -NoProfile -Command \"Start-Process -FilePath 'C:\\DroneHITL\\XboxBridge.exe' -ArgumentList '" + wsl_ip + " 9099'; Start-Sleep -Milliseconds 400; if (Get-Process -Name 'XboxBridge' -ErrorAction SilentlyContinue) { Write-Output 'RUNNING' } else { Write-Output 'FAIL' }\" 2>/dev/null";

    FILE* pfp = popen(ps_cmd.c_str(), "r");
    std::string result = "";
    if (pfp) {
        char pbuf[256];
        if (fgets(pbuf, sizeof(pbuf), pfp)) {
            char* ptoken = strtok(pbuf, "\r\n ");
            if (ptoken) result = ptoken;
        }
        pclose(pfp);
    }

    if (result == "RUNNING") {
        log_event("BRIDGE_LAUNCH", "Khởi chạy thành công XboxBridge.exe trên Windows! (Target: " + wsl_ip + ":9099)");
        std::cout << "[✓] Đã kích hoạt Cầu nối Tay Cầm Xbox trên Windows (C:\\DroneHITL\\XboxBridge.exe -> " << wsl_ip << ":9099)!" << std::endl;
        std::cout << "    [ℹ] Cửa sổ console Xbox đang hiển thị trên màn hình Windows | Log: C:\\DroneHITL\\XboxBridge.log" << std::endl;
        return true;
    } else {
        log_event("BRIDGE_LAUNCH", "Không thể tự động khởi chạy XboxBridge qua PowerShell (Trạng thái: " + result + ")");
        std::cerr << "[!] Cảnh báo: Chưa thể tự động khởi chạy XboxBridge.exe (Trạng thái: " << result << ")" << std::endl;
        std::cerr << "    Bạn có thể tự mở file trên Windows: C:\\DroneHITL\\XboxBridge.exe" << std::endl;
        return false;
    }
}

// Biến lưu trạng thái ước lượng từ Cảm biến (IMU + GPS + Barometer + Magnetometer -> EKF Sensor Fusion)
static std::mutex g_odom_mutex;
enum StateSourceMode {
    STATE_SENSOR_EKF = 0,
    STATE_WORLD_ODOM = 1,
    STATE_RAW_SENSOR = 2
};
static StateSourceMode g_state_source = STATE_SENSOR_EKF;
static DroneEstimation::StateEstimator g_estimator;
static float g_pos_x = 0, g_pos_y = 0, g_pos_z = 0;
static float g_vx = 0, g_vy = 0, g_vz = 0;
static float g_roll = 0, g_pitch = 0, g_yaw = 0;
static float g_p = 0, g_q = 0, g_r = 0;
static float g_qw = 1.0f, g_qx = 0.0f, g_qy = 0.0f, g_qz = 0.0f;
static bool g_odom_connected = false;

// Biến trạng thái toàn cục cho MAVLink Telemetry gửi sang QGroundControl
static DroneCore::VehicleState g_vehicle_state;
static DroneComm::MavlinkBridge g_mavlink_bridge;

void sync_estimated_state() {
    auto st = g_estimator.get_state();
    {
        std::lock_guard<std::mutex> lock(g_odom_mutex);
        g_pos_x = st.x;
        g_pos_y = st.y;
        g_pos_z = st.z;
        g_vx = st.vx_body;
        g_vy = st.vy_body;
        g_vz = st.vz_world;
        g_roll = st.roll;
        g_pitch = st.pitch;
        g_yaw = st.yaw;
        g_p = st.p;
        g_q = st.q;
        g_r = st.r;

        float cy_h = std::cos(st.yaw * 0.5f),   sy_h = std::sin(st.yaw * 0.5f);
        float cp_h = std::cos(st.pitch * 0.5f), sp_h = std::sin(st.pitch * 0.5f);
        float cr_h = std::cos(st.roll * 0.5f),  sr_h = std::sin(st.roll * 0.5f);
        g_qw = cr_h * cp_h * cy_h + sr_h * sp_h * sy_h;
        g_qx = sr_h * cp_h * cy_h - cr_h * sp_h * sy_h;
        g_qy = cr_h * sp_h * cy_h + sr_h * cp_h * sy_h;
        g_qz = cr_h * cp_h * sy_h - sr_h * sp_h * cy_h;
        if (st.is_healthy()) {
            g_odom_connected = true;
        }
    }

    g_vehicle_state.pos_x.store(st.x);
    g_vehicle_state.pos_y.store(st.y);
    g_vehicle_state.altitude.store(st.z);
    g_vehicle_state.vx.store(st.vx_body);
    g_vehicle_state.vy.store(st.vy_body);
    g_vehicle_state.vz.store(st.vz_world);
    g_vehicle_state.roll.store(st.roll);
    g_vehicle_state.pitch.store(st.pitch);
    g_vehicle_state.yaw.store(st.yaw);
    g_vehicle_state.p.store(st.p);
    g_vehicle_state.q.store(st.q);
    g_vehicle_state.r.store(st.r);
    if (st.is_healthy()) {
        g_vehicle_state.is_connected.store(true);
    }
}

void on_imu(const gz::msgs::IMU& msg) {
    float gx = static_cast<float>(msg.angular_velocity().x());
    float gy = static_cast<float>(msg.angular_velocity().y());
    float gz = static_cast<float>(msg.angular_velocity().z());
    float ax = static_cast<float>(msg.linear_acceleration().x());
    float ay = static_cast<float>(msg.linear_acceleration().y());
    float az = static_cast<float>(msg.linear_acceleration().z());

    if (g_state_source == STATE_RAW_SENSOR) {
        float raw_roll  = std::atan2(ay, az);
        float raw_pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));
        {
            std::lock_guard<std::mutex> lock(g_odom_mutex);
            g_p = gx;
            g_q = gy;
            g_r = gz;
            g_roll = raw_roll;
            g_pitch = raw_pitch;
            float cy_h = std::cos(g_yaw * 0.5f),   sy_h = std::sin(g_yaw * 0.5f);
            float cp_h = std::cos(g_pitch * 0.5f), sp_h = std::sin(g_pitch * 0.5f);
            float cr_h = std::cos(g_roll * 0.5f),  sr_h = std::sin(g_roll * 0.5f);
            g_qw = cr_h * cp_h * cy_h + sr_h * sp_h * sy_h;
            g_qx = sr_h * cp_h * cy_h - cr_h * sp_h * sy_h;
            g_qy = cr_h * sp_h * cy_h + sr_h * cp_h * sy_h;
            g_qz = cr_h * cp_h * sy_h - sr_h * sp_h * cy_h;
        }
        g_vehicle_state.roll.store(raw_roll);
        g_vehicle_state.pitch.store(raw_pitch);
        g_vehicle_state.p.store(gx);
        g_vehicle_state.q.store(gy);
        g_vehicle_state.r.store(gz);
        return;
    }

    double ts = static_cast<double>(msg.header().stamp().sec()) +
                static_cast<double>(msg.header().stamp().nsec()) * 1e-9;
    g_estimator.on_imu(ts, gx, gy, gz, ax, ay, az);
    sync_estimated_state();
}

void on_gps(const gz::msgs::NavSat& msg) {
    if (g_state_source == STATE_RAW_SENSOR) {
        static bool raw_gps_origin_set = false;
        static double raw_origin_lat = 47.397971057728974;
        static double raw_origin_lon = 8.546163739800146;
        static double raw_m_per_deg_lat = 111320.0;
        static double raw_m_per_deg_lon = 111320.0 * std::cos(47.397971057728974 * M_PI / 180.0);
        if (!raw_gps_origin_set) {
            raw_origin_lat = msg.latitude_deg();
            raw_origin_lon = msg.longitude_deg();
            raw_m_per_deg_lon = 111320.0 * std::cos(raw_origin_lat * M_PI / 180.0);
            raw_gps_origin_set = true;
        }
        float raw_x = static_cast<float>((msg.longitude_deg() - raw_origin_lon) * raw_m_per_deg_lon);
        float raw_y = static_cast<float>((msg.latitude_deg()  - raw_origin_lat) * raw_m_per_deg_lat);
        float ve = static_cast<float>(msg.velocity_east());
        float vn = static_cast<float>(msg.velocity_north());
        float vu = static_cast<float>(msg.velocity_up());

        float vx_b = 0.0f, vy_b = 0.0f;
        {
            std::lock_guard<std::mutex> lock(g_odom_mutex);
            float cy = std::cos(g_yaw);
            float sy = std::sin(g_yaw);
            vx_b =  cy * ve + sy * vn;
            vy_b = -sy * ve + cy * vn;
            g_pos_x = raw_x;
            g_pos_y = raw_y;
            g_vx = vx_b;
            g_vy = vy_b;
            g_vz = vu;
            g_odom_connected = true;
        }
        g_vehicle_state.pos_x.store(raw_x);
        g_vehicle_state.pos_y.store(raw_y);
        g_vehicle_state.vx.store(vx_b);
        g_vehicle_state.vy.store(vy_b);
        g_vehicle_state.vz.store(vu);
        g_vehicle_state.is_connected.store(true);
        return;
    }

    g_estimator.on_gps(
        msg.latitude_deg(),
        msg.longitude_deg(),
        msg.altitude(),
        static_cast<float>(msg.velocity_east()),
        static_cast<float>(msg.velocity_north()),
        static_cast<float>(msg.velocity_up())
    );
    sync_estimated_state();
}

void on_baro(const gz::msgs::FluidPressure& msg) {
    if (g_state_source == STATE_RAW_SENSOR) {
        float p_pa = static_cast<float>(msg.pressure());
        if (p_pa <= 10000.0f) return;
        static bool raw_baro_cal = false;
        static double raw_p0_sum = 0.0;
        static int raw_p0_cnt = 0;
        static float raw_p0 = 101325.0f;
        if (!raw_baro_cal) {
            raw_p0_sum += static_cast<double>(p_pa);
            raw_p0_cnt++;
            if (raw_p0_cnt >= 15) {
                raw_p0 = static_cast<float>(raw_p0_sum / static_cast<double>(raw_p0_cnt));
                raw_baro_cal = true;
            }
            return;
        }
        float raw_z = 44330.0f * (1.0f - std::pow(p_pa / raw_p0, 1.0f / 5.255f)) + 0.12f;
        {
            std::lock_guard<std::mutex> lock(g_odom_mutex);
            g_pos_z = raw_z;
        }
        g_vehicle_state.altitude.store(raw_z);
        return;
    }

    g_estimator.on_baro(static_cast<float>(msg.pressure()));
    sync_estimated_state();
}

void on_mag(const gz::msgs::Magnetometer& msg) {
    if (g_state_source == STATE_RAW_SENSOR) {
        float mx = static_cast<float>(msg.field_tesla().x());
        float my = static_cast<float>(msg.field_tesla().y());
        float mz = static_cast<float>(msg.field_tesla().z());
        float r = 0.0f, p = 0.0f;
        {
            std::lock_guard<std::mutex> lock(g_odom_mutex);
            r = g_roll;
            p = g_pitch;
        }
        float sr = std::sin(r), cr = std::cos(r);
        float sp = std::sin(p), cp = std::cos(p);
        float hx = cp * mx + sp * sr * my + sp * cr * mz;
        float hy = cr * my - sr * mz;
        if (hx * hx + hy * hy < 1e-12f) return;

        static bool raw_mag_cal = false;
        static double raw_hx_sum = 0.0, raw_hy_sum = 0.0;
        static int raw_mag_cnt = 0;
        static float raw_mag_ref = 0.0f;
        if (!raw_mag_cal) {
            raw_hx_sum += static_cast<double>(hx);
            raw_hy_sum += static_cast<double>(hy);
            raw_mag_cnt++;
            if (raw_mag_cnt >= 20) {
                raw_mag_ref = static_cast<float>(std::atan2(raw_hy_sum, raw_hx_sum));
                raw_mag_cal = true;
            }
            return;
        }
        float raw_yaw = DroneMath::normalize_angle(raw_mag_ref - std::atan2(hy, hx));
        {
            std::lock_guard<std::mutex> lock(g_odom_mutex);
            g_yaw = raw_yaw;
        }
        g_vehicle_state.yaw.store(raw_yaw);
        return;
    }

    g_estimator.on_mag(
        static_cast<float>(msg.field_tesla().x()),
        static_cast<float>(msg.field_tesla().y()),
        static_cast<float>(msg.field_tesla().z())
    );
}

void on_world_odometry(const gz::msgs::Odometry& msg) {
    float x = static_cast<float>(msg.pose().position().x());
    float y = static_cast<float>(msg.pose().position().y());
    float z = static_cast<float>(msg.pose().position().z());

    float qw = static_cast<float>(msg.pose().orientation().w());
    float qx = static_cast<float>(msg.pose().orientation().x());
    float qy = static_cast<float>(msg.pose().orientation().y());
    float qz = static_cast<float>(msg.pose().orientation().z());

    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
    DroneMath::quaternion_to_euler(qw, qx, qy, qz, roll, pitch, yaw);

    float vx_b = static_cast<float>(msg.twist().linear().x());
    float vy_b = static_cast<float>(msg.twist().linear().y());
    float vz_b = static_cast<float>(msg.twist().linear().z());

    float sp = std::sin(pitch), cp = std::cos(pitch);
    float sr = std::sin(roll),  cr = std::cos(roll);
    float vz_w = -sp * vx_b + cp * sr * vy_b + cp * cr * vz_b;

    float p = static_cast<float>(msg.twist().angular().x());
    float q = static_cast<float>(msg.twist().angular().y());
    float r = static_cast<float>(msg.twist().angular().z());

    {
        std::lock_guard<std::mutex> lock(g_odom_mutex);
        g_pos_x = x;
        g_pos_y = y;
        g_pos_z = z;
        g_vx = vx_b;
        g_vy = vy_b;
        g_vz = vz_w;
        g_roll = roll;
        g_pitch = pitch;
        g_yaw = yaw;
        g_p = p;
        g_q = q;
        g_r = r;
        g_qw = qw;
        g_qx = qx;
        g_qy = qy;
        g_qz = qz;
        g_odom_connected = true;
    }

    g_vehicle_state.pos_x.store(x);
    g_vehicle_state.pos_y.store(y);
    g_vehicle_state.altitude.store(z);
    g_vehicle_state.vx.store(vx_b);
    g_vehicle_state.vy.store(vy_b);
    g_vehicle_state.vz.store(vz_w);
    g_vehicle_state.roll.store(roll);
    g_vehicle_state.pitch.store(pitch);
    g_vehicle_state.yaw.store(yaw);
    g_vehicle_state.p.store(p);
    g_vehicle_state.q.store(q);
    g_vehicle_state.r.store(r);
    g_vehicle_state.is_connected.store(true);
}



static const char* algo_mode_name(ControlAlgoMode m, bool is_iftsmc = false) {
    switch (m) {
        case ALGO_ITSMC:     return is_iftsmc ? "IFTSMC" : "ITSMC";
        case ALGO_RL_CRITIC: return "RL-Critic+ESO";
        case ALGO_PID:       return "PID";
        default:             return "ITSMC";
    }
}

static std::string algo_log_subdir(ControlAlgoMode m, bool is_iftsmc = false) {
    switch (m) {
        case ALGO_ITSMC:     return is_iftsmc ? "iftsmc" : "itsmc";
        case ALGO_RL_CRITIC: return "critic";
        case ALGO_PID:       return "pid";
        default:             return "itsmc";
    }
}

static ControlAlgoMode parse_algo_arg(const std::string& val, bool& out_is_iftsmc) {
    out_is_iftsmc = false;
    if (val == "iftsmc" || val == "IFTSMC") {
        out_is_iftsmc = true;
        return ALGO_ITSMC;
    }
    if (val == "2" || val == "rl" || val == "RL" || val == "critic" || val == "rl_critic" || val == "rl-critic") {
        return ALGO_RL_CRITIC;
    }
    if (val == "3" || val == "pid" || val == "PID") {
        return ALGO_PID;
    }
    return ALGO_ITSMC;
}

/**
 * @brief Mô phỏng 1:1 lõi điều khiển ESP32 (200Hz) trực tiếp trên PC khi chạy --no-esp32
 */
class LocalFirmwareSim {
public:
    LocalFirmwareSim()
        : mixer_(FlightConfig::Mixer::MAX_MOTOR_ROT_VELOCITY),
          alt_pid_(FlightConfig::Altitude::HOVER_THRUST,
                   FlightConfig::Altitude::KP_ALT,
                   FlightConfig::Altitude::KI_ALT,
                   FlightConfig::Altitude::KV_DAMPING),
          itsmc_roll_(FlightConfig::ITSMC::ATT_K11, FlightConfig::ITSMC::ATT_K12,
                      FlightConfig::ITSMC::ATT_K2,  FlightConfig::ITSMC::ATT_K3,
                      FlightConfig::ITSMC::ATT_B_INV, FlightConfig::ITSMC::ATT_PHI_B,
                      FlightConfig::ITSMC::ATT_EPS_LIN, FlightConfig::ITSMC::ALPHA,
                      FlightConfig::ITSMC::ATT_MAX_INTEGRAL, FlightConfig::Attitude::MAX_TAU_ROLL),
          itsmc_pitch_(FlightConfig::ITSMC::ATT_K11, FlightConfig::ITSMC::ATT_K12,
                       FlightConfig::ITSMC::ATT_K2,  FlightConfig::ITSMC::ATT_K3,
                       FlightConfig::ITSMC::ATT_B_INV, FlightConfig::ITSMC::ATT_PHI_B,
                       FlightConfig::ITSMC::ATT_EPS_LIN, FlightConfig::ITSMC::ALPHA,
                       FlightConfig::ITSMC::ATT_MAX_INTEGRAL, FlightConfig::Attitude::MAX_TAU_PITCH),
          itsmc_yaw_(FlightConfig::ITSMC::YAW_K11, FlightConfig::ITSMC::YAW_K12,
                     FlightConfig::ITSMC::YAW_K2,  FlightConfig::ITSMC::YAW_K3,
                     FlightConfig::ITSMC::YAW_B_INV, FlightConfig::ITSMC::YAW_PHI_B,
                     FlightConfig::ITSMC::YAW_EPS_LIN, FlightConfig::ITSMC::ALPHA,
                     FlightConfig::ITSMC::YAW_MAX_INTEGRAL, FlightConfig::Attitude::MAX_TAU_YAW),
          itsmc_alt_(FlightConfig::Altitude::HOVER_THRUST,
                     FlightConfig::ITSMC::ALT_K11, FlightConfig::ITSMC::ALT_K12,
                     FlightConfig::ITSMC::ALT_K2,  FlightConfig::ITSMC::ALT_K3,
                     FlightConfig::ITSMC::ALT_B_INV,
                     FlightConfig::Altitude::MIN_TOTAL_THRUST, FlightConfig::Altitude::MAX_TOTAL_THRUST,
                     FlightConfig::ITSMC::ALT_PHI_B, FlightConfig::ITSMC::ALT_EPS_LIN) {
        motor_speeds_.fill(0.0f);
    }

    ActuatorPacket step(const SensorPacket& s, float outer_dt = 0.010f) {
        using namespace FlightConfig;
        const int substeps = 2;
        const float dt = outer_dt / static_cast<float>(substeps);
        ActuatorPacket out{};
        out.header[0] = 0x55;
        out.header[1] = 0xAA;

        for (int step_i = 0; step_i < substeps; ++step_i) {
            if (!init_yaw_done_) {
                target_yaw_rad_ = s.yaw;
                pos_ctrl_.set_anchor(s.x, s.y);
                rl_pos_ctrl_.set_anchor(s.x, s.y, s.z);
                target_alt_ = s.z;
                init_yaw_done_ = true;
            }

            ControlAlgoMode req_algo = (s.algo_mode <= ALGO_PID)
                                           ? static_cast<ControlAlgoMode>(s.algo_mode)
                                           : ALGO_ITSMC;
            if (req_algo != active_algo_) {
                int_roll_ = int_pitch_ = 0.0f;
                itsmc_roll_.reset(); itsmc_pitch_.reset(); itsmc_yaw_.reset(); itsmc_alt_.reset();
                alt_pid_.reset();
                rl_pos_ctrl_.reset(); rl_att_ctrl_.reset();
                pos_ctrl_.set_anchor(s.x, s.y);
                rl_pos_ctrl_.set_anchor(s.x, s.y, target_alt_);
                active_algo_ = req_algo;
            }

            bool cmd_armed = ((s.flags & CTRL_FLAG_ARMED) != 0) && ((s.flags & CTRL_FLAG_EMERGENCY) == 0);
            if (!cmd_armed) {
                state_ = State::DISARMED;
            } else if (state_ == State::DISARMED) {
                state_ = State::GROUND_IDLE;
                target_alt_ = s.z;
                pos_ctrl_.set_anchor(s.x, s.y);
                rl_pos_ctrl_.set_anchor(s.x, s.y, s.z);
            }

            if (state_ == State::DISARMED) {
                int_roll_ = int_pitch_ = 0.0f;
                itsmc_roll_.reset(); itsmc_pitch_.reset(); itsmc_yaw_.reset(); itsmc_alt_.reset();
                rl_pos_ctrl_.reset(); rl_att_ctrl_.reset();
                target_alt_ = s.z;
            } else if (state_ == State::GROUND_IDLE) {
                if (s.cmd_alt_vel > 0.15f || (s.flags & CTRL_FLAG_TAKEOFF)) {
                    state_ = State::FLYING;
                    target_alt_ = std::max(s.z + 0.10f, 0.25f);
                    pos_ctrl_.set_anchor(s.x, s.y);
                    rl_pos_ctrl_.set_anchor(s.x, s.y, target_alt_);
                    rl_att_ctrl_.reset();
                    itsmc_alt_.reset();
                }
            } else {
                bool alt_active = (s.flags & CTRL_FLAG_ALT_ACTIVE) != 0;
                if (s.flags & CTRL_FLAG_TAKEOFF) {
                    target_alt_ = std::min(FlightLogic::TAKEOFF_TARGET_ALT_M,
                                           target_alt_ + FlightLogic::TAKEOFF_STEP_PER_TICK);
                } else if (s.flags & CTRL_FLAG_LAND) {
                    target_alt_ = std::max(0.05f, target_alt_ - FlightLogic::LAND_STEP_PER_TICK);
                } else if (alt_active) {
                    target_alt_ = DroneMath::clamp(target_alt_ + s.cmd_alt_vel * dt, 0.05f, FlightLogic::MAX_FLIGHT_ALT_M);
                }
                if (s.z < FlightLogic::TOUCHDOWN_ALT_THRESHOLD && (s.cmd_alt_vel < -0.1f || (s.flags & CTRL_FLAG_LAND))) {
                    state_ = State::GROUND_IDLE;
                    target_alt_ = s.z;
                    itsmc_alt_.reset();
                }
            }

            std::array<float, 4> raw_speeds{0.0f, 0.0f, 0.0f, 0.0f};
            DroneControllers::PositionControlOutput pos_out;
            if (state_ == State::GROUND_IDLE) {
                raw_speeds.fill(Mixer::IDLE_MOTOR_ROT_VELOCITY);
            } else if (state_ == State::FLYING) {
                if (std::abs(s.cmd_yaw_rate) > 0.01f) {
                    target_yaw_rad_ = DroneMath::normalize_angle(target_yaw_rad_ + s.cmd_yaw_rate * dt);
                }
                bool drv_x = (s.flags & CTRL_FLAG_DRIVING_X) != 0;
                bool drv_y = (s.flags & CTRL_FLAG_DRIVING_Y) != 0;
                bool alt_now = (s.flags & CTRL_FLAG_ALT_ACTIVE) != 0;
                float target_vz = (s.flags & CTRL_FLAG_TAKEOFF)
                                      ? (FlightLogic::TAKEOFF_STEP_PER_TICK / dt)
                                      : ((s.flags & CTRL_FLAG_LAND) ? (-FlightLogic::LAND_STEP_PER_TICK / dt)
                                                                    : (alt_now ? s.cmd_alt_vel : 0.0f));

                float eff_thrust = Altitude::HOVER_THRUST;
                float tgt_r = 0.0f, tgt_p = 0.0f;
                float tau_r = 0.0f, tau_p = 0.0f, tau_y = 0.0f;

                if (active_algo_ == ALGO_RL_CRITIC) {
                    auto rl_out = rl_pos_ctrl_.update(
                        s.x, s.y, s.z, s.vx, s.vy, s.vz, s.yaw,
                        s.cmd_vx, s.cmd_vy, drv_x, drv_y,
                        target_alt_, target_vz, Position::MAX_TILT_DRIVING_DEG, dt
                    );
                    pos_out.roll_deg = rl_out.roll_deg;
                    pos_out.pitch_deg = rl_out.pitch_deg;
                    pos_out.is_hover = rl_out.is_hover;
                    pos_out.is_braking = rl_out.is_braking;
                    eff_thrust = rl_out.total_thrust;
                    if (s.z > FlightLogic::MIN_TAKEOFF_ALT_FOR_TILT) {
                        tgt_r = DroneMath::deg2rad(pos_out.roll_deg);
                        tgt_p = DroneMath::deg2rad(pos_out.pitch_deg);
                    } else {
                        rl_pos_ctrl_.set_anchor(s.x, s.y, target_alt_);
                    }
                    rl_att_ctrl_.update(tgt_r, tgt_p, target_yaw_rad_, s.roll, s.pitch, s.yaw,
                                        s.p, s.q, s.r, dt, tau_r, tau_p, tau_y);
                } else {
                    pos_out = pos_ctrl_.update(s.x, s.y, s.vx, s.vy, s.yaw, s.cmd_vx, s.cmd_vy,
                                               drv_x, drv_y, Position::MAX_TILT_DRIVING_DEG, dt);
                    float total_thrust = (active_algo_ == ALGO_ITSMC)
                                             ? itsmc_alt_.compute_thrust(target_alt_, s.z, s.vz, dt)
                                             : alt_pid_.compute_thrust(target_alt_, s.z, s.vz, dt);
                    float cos_t = std::max(Altitude::MIN_COS_TILT, std::cos(s.roll) * std::cos(s.pitch));
                    eff_thrust = total_thrust / cos_t;
                    if (s.z > FlightLogic::MIN_TAKEOFF_ALT_FOR_TILT) {
                        tgt_r = DroneMath::deg2rad(pos_out.roll_deg);
                        tgt_p = DroneMath::deg2rad(pos_out.pitch_deg);
                    } else {
                        pos_ctrl_.set_anchor(s.x, s.y);
                    }
                    if (active_algo_ == ALGO_ITSMC) {
                        tau_r = itsmc_roll_.update(tgt_r, s.roll, s.p, dt);
                        tau_p = itsmc_pitch_.update(tgt_p, s.pitch, s.q, dt);
                        tau_y = itsmc_yaw_.update_error(DroneMath::normalize_angle(target_yaw_rad_ - s.yaw), s.r, dt);
                    } else {
                        float er = tgt_r - s.roll;
                        int_roll_ = DroneMath::clamp(int_roll_ + er * dt, -Attitude::INT_ATT_LIMIT, Attitude::INT_ATT_LIMIT);
                        tau_r = Attitude::KP_ATT * er + Attitude::KI_ATT * int_roll_ - Attitude::KD_ATT * s.p;
                        float ep = tgt_p - s.pitch;
                        int_pitch_ = DroneMath::clamp(int_pitch_ + ep * dt, -Attitude::INT_ATT_LIMIT, Attitude::INT_ATT_LIMIT);
                        tau_p = Attitude::KP_ATT * ep + Attitude::KI_ATT * int_pitch_ - Attitude::KD_ATT * s.q;
                        tau_y = Attitude::KP_YAW * DroneMath::normalize_angle(target_yaw_rad_ - s.yaw) - Attitude::KD_YAW * s.r;
                    }
                }
                tau_r = DroneMath::clamp(tau_r, -Attitude::MAX_TAU_ROLL, Attitude::MAX_TAU_ROLL);
                tau_p = DroneMath::clamp(tau_p, -Attitude::MAX_TAU_PITCH, Attitude::MAX_TAU_PITCH);
                tau_y = DroneMath::clamp(tau_y, -Attitude::MAX_TAU_YAW, Attitude::MAX_TAU_YAW);
                raw_speeds = mixer_.compute_motor_speeds(eff_thrust, tau_r, tau_p, tau_y, true);
                for (auto& sp : raw_speeds) sp = std::max(Mixer::IDLE_MOTOR_ROT_VELOCITY, sp);
            }

            const float max_delta = Mixer::MAX_MOTOR_SLEW_RATE * dt;
            for (size_t i = 0; i < 4; ++i) {
                motor_speeds_[i] += DroneMath::clamp(raw_speeds[i] - motor_speeds_[i], -max_delta, max_delta);
            }

            if (step_i == substeps - 1) {
                out.w0 = motor_speeds_[0]; out.w1 = motor_speeds_[1];
                out.w2 = motor_speeds_[2]; out.w3 = motor_speeds_[3];
                out.target_pitch_deg = (state_ == State::FLYING) ? pos_out.pitch_deg : 0.0f;
                out.target_roll_deg  = (state_ == State::FLYING) ? pos_out.roll_deg : 0.0f;
                out.status_flags = 0;
                if (state_ != State::DISARMED) out.status_flags |= 1;
                if (pos_out.is_braking) out.status_flags |= 2;
                if (pos_out.is_hover) out.status_flags |= 4;
                out.status_flags |= static_cast<uint8_t>((static_cast<uint8_t>(active_algo_) & 0x03) << 4);
                out.checksum = compute_packet_checksum((uint8_t*)&out + 2, sizeof(ActuatorPacket) - 3);
            }
        }
        return out;
    }

    float get_rl_wp(int idx) const { return rl_pos_ctrl_.get_wp(idx); }
    float get_rl_we(int idx) const { return rl_att_ctrl_.get_we(idx); }

private:
    enum class State { DISARMED, GROUND_IDLE, FLYING };
    State state_{State::DISARMED};
    ControlAlgoMode active_algo_{ALGO_ITSMC};
    DroneControllers::MotorMixer mixer_;
    DroneControllers::PositionController pos_ctrl_;
    DroneControllers::AltitudeController alt_pid_;
    DroneControl::ITSMCController itsmc_roll_, itsmc_pitch_, itsmc_yaw_;
    DroneControl::ITSMCAltitudeController itsmc_alt_;
    DroneControl::RLCriticPositionController rl_pos_ctrl_;
    DroneControl::RLCriticAttitudeController rl_att_ctrl_;
    std::array<float, 4> motor_speeds_{};
    float target_alt_{0.15f};
    float target_yaw_rad_{0.0f};
    float int_roll_{0.0f}, int_pitch_{0.0f};
    bool init_yaw_done_{false};
};

int main(int argc, char** argv) {
    // Khởi tạo hệ thống ghi file log
    init_logging();
    log_event("STARTUP", "Khởi động cầu nối Drone HITL (ESP32 <-> Gazebo Sim)");

    bool auto_mode_enabled = false;
    bool figure8_autostart = false;
    bool no_esp32 = false;
    bool auto_exit = false;
    bool is_iftsmc = false;
    bool inject_disturbance = false;
    DroneControl::Figure8Config f8_cfg;
    ControlAlgoMode selected_algo = ALGO_ITSMC;
    std::string serial_port = "";
    std::string weights_log_path = "";
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--auto" || arg == "-a") {
            auto_mode_enabled = true;
        } else if (arg == "--figure8" || arg == "--fig8" || arg == "-8") {
            auto_mode_enabled = true;
            figure8_autostart = true;
        } else if (arg == "--laps" && i + 1 < argc) {
            f8_cfg.num_laps = std::atoi(argv[++i]);
        } else if (arg == "--f8-ax" && i + 1 < argc) {
            f8_cfg.amp_x = std::stof(argv[++i]);
        } else if (arg == "--f8-ay" && i + 1 < argc) {
            f8_cfg.amp_y = std::stof(argv[++i]);
        } else if (arg == "--f8-alt" && i + 1 < argc) {
            f8_cfg.altitude = std::stof(argv[++i]);
        } else if (arg == "--f8-period" && i + 1 < argc) {
            f8_cfg.period_s = std::stof(argv[++i]);
        } else if (arg == "--no-esp32") {
            no_esp32 = true;
        } else if (arg == "--auto-exit") {
            auto_exit = true;
        } else if (arg == "--log-weights" && i + 1 < argc) {
            weights_log_path = argv[++i];
        } else if (arg == "--disturb" || arg == "--disturbance") {
            inject_disturbance = true;
        } else if (arg == "--no-estimator" || arg == "--world-odom") {
            g_state_source = STATE_WORLD_ODOM;
        } else if (arg == "--raw-sensor") {
            g_state_source = STATE_RAW_SENSOR;
        } else if (arg == "--algo" && i + 1 < argc) {
            selected_algo = parse_algo_arg(argv[++i], is_iftsmc);
        } else if (arg.rfind("--algo=", 0) == 0) {
            selected_algo = parse_algo_arg(arg.substr(7), is_iftsmc);
        } else if (arg.rfind("/dev/", 0) == 0) {
            serial_port = arg;
        } else if (serial_port.empty() && arg[0] != '-') {
            serial_port = arg;
        }
    }

    std::cout << "[★] Thuật toán điều khiển đã chọn: " << algo_mode_name(selected_algo, is_iftsmc)
              << (no_esp32 ? " [PC SIL --no-esp32]" : " [ESP32 HITL]") << std::endl;
    log_event("ALGO_SELECT", std::string("Thuật toán: ") + algo_mode_name(selected_algo, is_iftsmc));

    if (!serial_port.empty()) {
        int test_fd = open(serial_port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (test_fd >= 0) {
            close(test_fd);
        } else {
            std::cerr << "[!] Cổng chỉ định (" << serial_port << ") không mở được. Đang tự động quét cổng thay thế..." << std::endl;
            serial_port = "";
        }
    }

    if (serial_port.empty()) {
        // Tự động quét tìm cổng ESP32 đang hoạt động (ưu tiên cổng mới nhất ttyUSB1, ttyUSB2... trước)
        const std::vector<std::string> candidates = {
            "/dev/ttyUSB3", "/dev/ttyUSB2", "/dev/ttyUSB1", "/dev/ttyUSB0",
            "/dev/ttyACM2", "/dev/ttyACM1", "/dev/ttyACM0"
        };
        for (const auto& dev : candidates) {
            int test_fd = open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
            if (test_fd >= 0) {
                close(test_fd);
                serial_port = dev;
                break;
            }
        }
        if (serial_port.empty()) {
            serial_port = "/dev/ttyUSB0";
        }
    }

    log_event("STARTUP", "Cổng Serial được chọn: " + serial_port);

    std::cout << "============================================================" << std::endl;
    std::cout << " CẦU NỐI HARDWARE-IN-THE-LOOP (HITL) ESP32 <-> GAZEBO SIM" << std::endl;
    std::cout << " Điều khiển Quadrotor x500 bằng Lõi Firmware trên ESP32" << std::endl;
    std::cout << "============================================================" << std::endl;
    std::cout << " Cổng Serial: " << serial_port << " (Tốc độ: 921600 baud)" << std::endl;
    std::cout << " Log hệ thống: ./hitl_bridge.log (WSL) & C:\\DroneHITL\\XboxBridge.log (Windows)" << std::endl;
    std::cout << "------------------------------------------------------------" << std::endl;
    std::cout << " [🎮 HƯỚNG DẪN ĐIỀU KHIỂN TAY CẦM XBOX 360]:" << std::endl;
    std::cout << "   • [Nút Y]           : CẤT CÁNH lên 2.0m (Takeoff)" << std::endl;
    std::cout << "   • [Nút A]           : HẠ CÁNH an toàn (Safe Land)" << std::endl;
    std::cout << "   • [Con lăn trái ↑↓] : ĐIỀU KHIỂN ĐỘ CAO (Bay lên / Hạ xuống)" << std::endl;
    std::cout << "   • [Con lăn trái ←→] : XOAY HƯỚNG YAW (Trái / Phải)" << std::endl;
    std::cout << "   • [Con lăn phải ↑↓] : TIẾN / LÙI (Pitch)" << std::endl;
    std::cout << "   • [Con lăn phải ←→] : TRÁI / PHẢI (Roll)" << std::endl;
    std::cout << "   • [Nút X / B]       : XOAY TRÁI (CCW) / XOAY PHẢI (CW)" << std::endl;
    std::cout << "   • [Nút RB]          : KHÓA CAMERA bám theo drone" << std::endl;
    std::cout << "   • [Nút LB + Cần phải]: LỘN NHÀO 360° (ACRO FLIP: Trái/Phải/Tới/Lui)" << std::endl;
    std::cout << "   • [Nút BACK]        : Phanh dừng khẩn cấp / DISARM" << std::endl;
    std::cout << "------------------------------------------------------------" << std::endl;
    std::cout << " [⌨️ BÀN PHÍM DỰ PHÒNG]:" << std::endl;
    std::cout << "   • [Y hoặc Q] Cất cánh | [A] Hạ cánh | [W / S] Độ cao | [I/K/J/L] Lái" << std::endl;
    std::cout << "   • [Z / C] Xoay Yaw | [F] Khóa Camera | [R + J/L/I/K] Lộn 360°" << std::endl;
    std::cout << "   • [SPACE] Phanh khẩn | [X] Thoát" << std::endl;
    std::cout << "============================================================\n" << std::endl;

    // 1. Mở cổng Serial kết nối ESP32 (hoặc bỏ qua nếu chạy PC SIL --no-esp32)
    int serial_fd = -1;
    LocalFirmwareSim local_fw;
    if (!no_esp32) {
        serial_fd = open_serial_port(serial_port);
        if (serial_fd < 0) {
            log_event("SERIAL", "LỖI: Không thể mở cổng Serial: " + serial_port);
            std::cerr << "[!] KHÔNG THỂ MỞ CỔNG SERIAL: " << serial_port << std::endl;
            std::cerr << "    Gợi ý:" << std::endl;
            std::cerr << "    - Cắm ESP32 vào cổng USB máy tính hoặc dùng cờ --no-esp32 để chạy mô phỏng trên PC." << std::endl;
            std::cerr << "    - Nếu dùng WSL2, hãy dùng 'usbipd' để attach cổng USB vào WSL." << std::endl;
            std::cerr << "    - Kiểm tra quyền truy cập: sudo chmod 666 " << serial_port << std::endl;
            std::cerr << "    - Hoặc chạy với cú pháp: " << argv[0] << " /dev/ttyACM0 (hoặc cổng tương ứng)" << std::endl;
            return -1;
        }
        log_event("SERIAL", "Mở thành công cổng Serial " + serial_port + " @ 921600 baud");
        std::cout << "[✓] Đã mở thành công cổng Serial " << serial_port << " ở tốc độ 921600 baud!" << std::endl;
    } else {
        std::cout << "[✓] Chế độ --no-esp32: Chạy trực tiếp lõi điều khiển "
                  << algo_mode_name(selected_algo, is_iftsmc) << " @ 200Hz trên PC!" << std::endl;
    }

    // 2. Khởi tạo UDP Socket và Cầu nối Tay Cầm Xbox 360
    int udp_sock = create_udp_receiver_socket(9099);
    std::string wsl_ip = get_wsl_ip();
    if (udp_sock >= 0) {
        log_event("UDP", "Socket UDP 9099 đã mở thành công. WSL IP: " + wsl_ip);
        std::cout << "[✓] Đã mở cổng UDP 9099 nhận tín hiệu tay cầm (IP WSL: " << wsl_ip << ")" << std::endl;
    } else {
        log_event("UDP", "CẢNH BÁO: Không thể mở socket UDP 9099!");
        std::cerr << "[!] Cảnh báo: Không thể mở socket UDP 9099 cho tay cầm!" << std::endl;
    }

    // Tự động khởi chạy cầu nối Xbox Windows bridge nếu có (bỏ qua khi chạy --auto-exit không tương tác)
    if (!auto_exit) {
        std::string bridge_exe = find_xbox_bridge_exe();
        if (!bridge_exe.empty()) {
            launch_xbox_bridge_windows(bridge_exe, wsl_ip);
        } else {
            log_event("BRIDGE_LAUNCH", "Không tìm thấy file XboxBridge.exe trong các thư mục định sẵn");
            std::cout << "[ℹ] Chờ nhận tín hiệu tay cầm qua cổng UDP 9099..." << std::endl;
        }
    }

    // 3. Khởi tạo Gazebo Transport IPC
    gz::transport::Node gz_node;
    bool sub_ok = true;
    if (g_state_source == STATE_SENSOR_EKF || g_state_source == STATE_RAW_SENSOR) {
        if (g_state_source == STATE_SENSOR_EKF) {
            std::cout << "[★] Nguồn trạng thái: 4 Cảm biến thô + StateEstimator (Kalman/Complementary)" << std::endl;
            g_estimator.set_gps_origin(47.397971057728974, 8.546163739800146, 0.0);
            g_estimator.set_mag_reference(6e-6f, 2.3e-5f, -4.2e-5f);
        } else {
            std::cout << "[★] Nguồn trạng thái: 4 Cảm biến THÔ TRỰC TIẾP (KHÔNG qua StateEstimator)" << std::endl;
        }

        sub_ok &= gz_node.Subscribe("/world/default/model/x500/link/base_link/sensor/imu_sensor/imu", on_imu);
        sub_ok &= gz_node.Subscribe("/world/default/model/x500/link/base_link/sensor/navsat_sensor/navsat", on_gps);
        sub_ok &= gz_node.Subscribe("/world/default/model/x500/link/base_link/sensor/air_pressure_sensor/air_pressure", on_baro);
        sub_ok &= gz_node.Subscribe("/world/default/model/x500/link/base_link/sensor/magnetometer_sensor/magnetometer", on_mag);
        if (!sub_ok) {
            std::cerr << "[!] Không thể subscribe đủ 4 topic cảm biến (IMU, NavSat, Baro, Mag) từ Gazebo!" << std::endl;
            close(serial_fd);
            if (udp_sock >= 0) close(udp_sock);
            system("pkill -f xbox_controller_bridge.exe 2>/dev/null");
            return -1;
        }
    } else {
        std::cout << "[★] Nguồn trạng thái: ĐỌC THẲNG PHYSICS / Gazebo Odometry (/model/x500/odometry)" << std::endl;
        sub_ok &= gz_node.Subscribe("/model/x500/odometry", on_world_odometry);
        if (!sub_ok) {
            std::cerr << "[!] Không thể subscribe topic /model/x500/odometry từ Gazebo!" << std::endl;
            close(serial_fd);
            if (udp_sock >= 0) close(udp_sock);
            system("pkill -f xbox_controller_bridge.exe 2>/dev/null");
            return -1;
        }
    }
    auto motor_pub = gz_node.Advertise<gz::msgs::Actuators>("/x500/command/motor_speed");
    auto motor_pub_alt = gz_node.Advertise<gz::msgs::Actuators>("/model/x500/command/motor_speed");
    if (!motor_pub) {
        std::cerr << "[!] Không thể advertise topic /x500/command/motor_speed!" << std::endl;
        close(serial_fd);
        if (udp_sock >= 0) close(udp_sock);
        system("pkill -f xbox_controller_bridge.exe 2>/dev/null");
        return -1;
    }
    std::cout << "[*] Đang chờ Gazebo Sim xuất đủ 4 cảm biến (IMU + GPS + Baro + Mag) cho EKF..." << std::endl;
    while (!g_odom_connected) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::cout << "[✓] Đã nhận đủ 4 cảm biến & kích hoạt EKF Sensor Fusion chuẩn PX4!" << std::endl;

    // Camera tự động Follow drone x500 khi khởi động và trong suốt quá trình bay
    auto cam_pub = gz_node.Advertise<gz::msgs::CameraTrack>("/gui/track");
    auto send_camera_follow = [&cam_pub]() {
        gz::msgs::CameraTrack msg;
        msg.set_track_mode(gz::msgs::CameraTrack::FOLLOW);
        msg.mutable_follow_target()->set_name("x500");
        msg.mutable_follow_target()->set_type(gz::msgs::Entity::MODEL);
        msg.set_follow_pgain(0.08);
        auto* fo = msg.mutable_follow_offset();
        fo->set_x(-3.5);
        fo->set_y(0.0);
        fo->set_z(1.8);
        cam_pub.Publish(msg);
    };

    // Luồng nền tự động gửi lệnh Follow camera định kỳ 20s đầu để đảm bảo Gazebo GUI bắt được sau khi khởi động
    std::thread([send_camera_follow]() {
        for (int i = 0; i < 20; ++i) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
            send_camera_follow();
        }
    }).detach();
    std::cout << "[✓] Đã kích hoạt Camera tự động Follow drone x500!" << std::endl;

    // Khởi tạo hệ thống âm thanh động cơ (start.mp3 và continue.mp3)
    DroneSoundManager sound_mgr;
    sound_mgr.init();

    // Khởi tạo Bộ dẫn đường tự động Waypoint Navigator
    DroneControl::WaypointNavigator waypoint_nav;
    g_mavlink_bridge.set_navigator(&waypoint_nav);

    // Khởi tạo Bộ ghi log bám quỹ đạo TrajectoryLogger phục vụ vẽ đồ thị định lượng
    DroneUtils::TrajectoryLogger traj_logger;
    auto traj_start_time = std::chrono::steady_clock::now();
    std::ofstream weights_file;
    if (!weights_log_path.empty()) {
        weights_file.open(weights_log_path, std::ios::out | std::ios::trunc);
        if (weights_file.is_open()) {
            weights_file << "time_s,wp0,wp1,wp2,wp3,wp4,wp5,wp6,wp7,wp8,we0,we1,we2,we3,we4,we5,we6,we7,we8\n";
        }
    }

    waypoint_nav.set_waypoint_reached_callback([](uint16_t seq) {
        g_mavlink_bridge.send_mission_item_reached(seq);
        std::cout << "\n[🗺️ MISSION] [✓] Đã tới Waypoint #" << seq << " thành công!" << std::endl;
    });

    waypoint_nav.set_current_seq_callback([](uint16_t seq) {
        g_mavlink_bridge.send_mission_current(seq);
    });

    waypoint_nav.set_status_callback([](const std::string& msg, uint8_t severity) {
        g_mavlink_bridge.send_statustext(msg, severity);
    });

    // Khởi động cầu nối MAVLink Telemetry UDP 14550 tới QGroundControl trên Windows
    g_mavlink_bridge.init(&g_vehicle_state);
    g_mavlink_bridge.set_auto_allowed(auto_mode_enabled);
    std::cout << "[✓] Đã kích hoạt MAVLink UDP Gateway & Waypoint Navigator (Port 14550 -> QGroundControl)!" << std::endl;

    if (auto_mode_enabled) {
        std::cout << "\n\033[1;36m╔══════════════════════════════════════════════════════════════╗\033[0m" << std::endl;
        std::cout << "\033[1;36m║  🤖 CHẾ ĐỘ BAY: TỰ ĐỘNG (--auto)                            ║\033[0m" << std::endl;
        std::cout << "\033[1;36m║  • QGroundControl: Được phép Guided (Click & Fly) & Mission  ║\033[0m" << std::endl;
        std::cout << "\033[1;36m║  • Gạt cần lái Xbox/Phím bất kỳ lúc nào để ngắt tự động      ║\033[0m" << std::endl;
        std::cout << "\033[1;36m╚══════════════════════════════════════════════════════════════╝\033[0m\n" << std::endl;
    } else {
        std::cout << "\n\033[1;33m╔══════════════════════════════════════════════════════════════╗\033[0m" << std::endl;
        std::cout << "\033[1;33m║  🎮 CHẾ ĐỘ BAY: THỦ CÔNG THUẦN TÚY (Mặc định)               ║\033[0m" << std::endl;
        std::cout << "\033[1;33m║  • Lái bằng Tay cầm Xbox 360 / Bàn phím                      ║\033[0m" << std::endl;
        std::cout << "\033[1;33m║  • QGroundControl: Chỉ dùng giám sát số liệu Telemetry       ║\033[0m" << std::endl;
        std::cout << "\033[1;33m║  💡 Muốn bật bay tự động, khởi động lại: ./run.sh --auto     ║\033[0m" << std::endl;
        std::cout << "\033[1;33m╚══════════════════════════════════════════════════════════════╝\033[0m\n" << std::endl;
    }

    set_nonblocking_terminal(true);

    // Trạng thái lệnh người lái
    bool is_armed = false;

    // Đăng ký callback nhận lệnh ARM / DISARM từ QGroundControl
    g_mavlink_bridge.set_arm_callback([&is_armed](bool arm) {
        is_armed = arm;
        std::cout << "\n[📡 QGC] Nhận lệnh từ QGroundControl: " << (arm ? "ARM (MỞ KHÓA)" : "DISARM (KHÓA)") << std::endl;
    });
    float max_speed_mps = 4.5f; // Mặc định 4.5 m/s (16.2 km/h) - Nhanh, linh hoạt tiệm cận PX4
    float target_vx_cmd = 0.0f;
    float target_vy_cmd = 0.0f;
    float alt_vel_cmd = 0.0f;
    float yaw_rate_cmd = 0.0f;

    auto last_pitch_key_time = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    auto last_roll_key_time  = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    auto last_alt_key_time   = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    auto last_yaw_key_time   = std::chrono::steady_clock::now() - std::chrono::seconds(1);

    int pitch_hits = 0;
    int roll_hits = 0;
    bool req_takeoff = false;
    bool req_land = false;
    bool running = true;

    // Trạng thái Acrobatic 360 Flip Maneuver
    enum FlipDirection {
        FLIP_NONE = 0,
        FLIP_LEFT,   // Roll trái (-X)
        FLIP_RIGHT,  // Roll phải (+X)
        FLIP_FRONT,  // Pitch tới (+Y)
        FLIP_BACK    // Pitch lui (-Y)
    };

    enum FlipPhase {
        PHASE_IDLE = 0,
        PHASE_POPUP,    // Bật vọt lấy quán tính độ cao (~130ms @ 920 rad/s)
        PHASE_ROTATING, // Xoay vòng 360° dứt khoát (~160-260ms @ 740 rad/s)
        PHASE_BRAKING,  // Phanh ngược chiều góc (~60-90ms @ 720 rad/s)
        PHASE_RECOVERY  // Đón drone, triệt tiêu rơi tự do và khóa thăng bằng (~180ms)
    };

    FlipPhase flip_phase = PHASE_IDLE;
    FlipDirection flip_dir = FLIP_NONE;
    auto flip_phase_start = std::chrono::steady_clock::now();
    bool flip_passed_inverted = false;
    float flip_start_z = 0.0f;

    auto last_lb_press_time = std::chrono::steady_clock::now() - std::chrono::seconds(5);
    bool lb_flip_armed = false;

    // Trạng thái Tay cầm Xbox 360
    XboxUdpPacket latest_xbox_pkt;
    memset(&latest_xbox_pkt, 0, sizeof(latest_xbox_pkt));
    uint16_t last_xbox_buttons = 0;
    bool xbox_connected = false;
    uint32_t total_udp_packets = 0;
    auto last_xbox_pkt_time = std::chrono::steady_clock::now() - std::chrono::seconds(5);

    // Socket UDP phát Telemetry sang Web Oscilloscope (cổng 9098)
    int osc_sock = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in osc_addr;
    memset(&osc_addr, 0, sizeof(osc_addr));
    osc_addr.sin_family = AF_INET;
    osc_addr.sin_port = htons(9098);
    inet_pton(AF_INET, "127.0.0.1", &osc_addr.sin_addr);

    // Bộ đệm nhận UART từ ESP32
    std::vector<uint8_t> rx_buffer;
    rx_buffer.reserve(256);

    uint32_t tx_packets = 0;
    uint32_t rx_packets = 0;
    float last_esp_pitch = 0.0f;
    float last_esp_roll = 0.0f;
    float last_motor_w0 = 0.0f;
    float last_motor_w1 = 0.0f;
    float last_motor_w2 = 0.0f;
    float last_motor_w3 = 0.0f;

    auto loop_start = std::chrono::steady_clock::now();
    auto last_hud_time = std::chrono::steady_clock::now();
    auto last_osc_broadcast_time = std::chrono::steady_clock::now();

    while (running) {
        auto now = std::chrono::steady_clock::now();

        // 1. Đọc dữ liệu từ Tay cầm Xbox 360 qua UDP (nếu có)
        if (udp_sock >= 0) {
            XboxUdpPacket temp_pkt;
            while (recv(udp_sock, &temp_pkt, sizeof(temp_pkt), 0) == sizeof(temp_pkt)) {
                if (temp_pkt.magic == 0x58424F58) {
                    total_udp_packets++;
                    if (total_udp_packets == 1) {
                        log_event("XBOX_UDP", "Đã nhận gói UDP đầu tiên từ XboxBridge! is_connected=" + std::to_string((int)temp_pkt.is_connected));
                        std::cout << "\n[✓ XBOX] Đã nhận tín hiệu từ Windows XboxBridge! (" << (temp_pkt.is_connected ? "Tay cầm: SẴN SÀNG" : "Tay cầm: CHƯA CẮM") << ")" << std::endl;
                    }
                    latest_xbox_pkt = temp_pkt;
                    last_xbox_pkt_time = now;
                    bool prev_state = xbox_connected;
                    xbox_connected = (temp_pkt.is_connected != 0);
                    if (!prev_state && xbox_connected) {
                        log_event("XBOX_STATE", "Tay cầm Xbox ĐÃ ĐƯỢC CẮM / KẾT NỐI!");
                        std::cout << "\n[🎮 XBOX] Tay cầm đã kết nối! Bạn có thể nhấn Y để cất cánh." << std::endl;
                    } else if (prev_state && !xbox_connected) {
                        log_event("XBOX_STATE", "Tay cầm Xbox ĐÃ BỊ RÚT / MẤT KẾT NỐI!");
                    }
                }
            }
        }

        // Kiểm tra timeout kết nối tay cầm (mất tín hiệu > 500ms)
        if (std::chrono::duration<double>(now - last_xbox_pkt_time).count() > 0.5) {
            if (xbox_connected) {
                log_event("XBOX_TIMEOUT", "Mất tín hiệu UDP từ XboxBridge (> 500ms)");
            }
            xbox_connected = false;
        }

        // Xử lý các nút bấm và con lăn trên Tay Cầm Xbox 360
        float gp_vx = 0.0f;
        float gp_vy = 0.0f;
        float gp_alt_vel = 0.0f;
        float gp_yaw_rate = 0.0f;
        bool gp_pitch_active = false;
        bool gp_roll_active = false;
        bool gp_alt_active = false;
        bool gp_yaw_active = false;

        if (xbox_connected) {
            uint16_t btns = latest_xbox_pkt.buttons;

            // Phím Y: Bật / Tắt ARM động cơ (Quay không tải tại chỗ)
            if ((btns & XBOX_BTN_Y) && !(last_xbox_buttons & XBOX_BTN_Y)) {
                is_armed = !is_armed;
                req_takeoff = false;
                req_land = false;
                send_camera_follow();
                if (is_armed) {
                    log_event("XBOX_BTN", "Nút Y được bấm -> ARM ĐỘNG CƠ (Quay không tải tại chỗ)");
                    std::cout << "\n[⚡ ARM] Nút Y Xbox 360 -> ĐÃ ARM! Cánh quạt quay nhẹ tại chỗ. Đẩy cần ga Z lên để cất cánh!" << std::endl;
                } else {
                    log_event("XBOX_BTN", "Nút Y được bấm -> DISARM ĐỘNG CƠ");
                    std::cout << "\n[🛑 DISARM] Nút Y Xbox 360 -> ĐÃ DISARM! Động cơ ngừng quay." << std::endl;
                }
            }

            // Phím A: Hạ cánh
            if ((btns & XBOX_BTN_A) && !(last_xbox_buttons & XBOX_BTN_A)) {
                req_land = true;
                req_takeoff = false;
                log_event("XBOX_BTN", "Nút A được bấm -> HẠ CÁNH AN TOÀN");
                std::cout << "\n[🛑 LAND] Nút A Xbox 360 -> HẠ CÁNH AN TOÀN!" << std::endl;
            }

            // Phím BACK: Phanh khẩn cấp / Disarm
            if ((btns & XBOX_BTN_BACK) && !(last_xbox_buttons & XBOX_BTN_BACK)) {
                is_armed = false;
                req_takeoff = false;
                req_land = false;
                log_event("XBOX_BTN", "Nút BACK được bấm -> PHANH KHẨN CẤP / DISARM");
                std::cout << "\n[⚠️ EMERGENCY] Nút BACK Xbox 360 -> Phanh khẩn cấp / DISARM!" << std::endl;
            }

            // Phím RB: Khóa lại góc nhìn camera tự động bám theo Drone (Follow Mode)
            if ((btns & XBOX_BTN_RB) && !(last_xbox_buttons & XBOX_BTN_RB)) {
                send_camera_follow();
                log_event("XBOX_BTN", "Nút RB được bấm -> KHÓA CAMERA THEO DRONE");
                std::cout << "\n[📷 CAMERA] Nút RB Xbox 360 -> Tự động khóa góc nhìn bám theo drone!" << std::endl;
            }

            // Nút LB: Vũ trang cho cú lộn 360° (Acrobatic Flip)
            // Nhấn LB, sau đó trong vòng 0.35s nếu gạt cần phải (Trái/Phải/Lên/Xuống) thì thực hiện lộn
            if ((btns & XBOX_BTN_LB) && !(last_xbox_buttons & XBOX_BTN_LB)) {
                last_lb_press_time = now;
                lb_flip_armed = true;
                std::cout << "\n[⚡ FLIP READY] Đã nhấn LB! Gạt cần phải (Trái/Phải/Lên/Xuống) trong 0.3s để lộn 360°!" << std::endl;
            }

            // Phím X: Xoay quanh trục sang trái (Yaw Left CCW)
            if (btns & XBOX_BTN_X) {
                gp_yaw_rate = 0.70f;
                gp_yaw_active = true;
            }
            // Phím B: Xoay quanh trục sang phải (Yaw Right CW)
            else if (btns & XBOX_BTN_B) {
                gp_yaw_rate = -0.70f;
                gp_yaw_active = true;
            }

            // Vùng chết (Deadband) chống rung trôi cần analog khi buông tay
            constexpr int DEADZONE = 9500;

            // Con lăn trái (Left Stick X): Điều khiển hướng quay quanh trục (Yaw Rate)
            if (latest_xbox_pkt.thumb_lx > DEADZONE) {
                gp_yaw_rate = -static_cast<float>(latest_xbox_pkt.thumb_lx - DEADZONE) / (32767.0f - DEADZONE) * 1.8f;
                gp_yaw_active = true;
            } else if (latest_xbox_pkt.thumb_lx < -DEADZONE) {
                gp_yaw_rate = static_cast<float>(-latest_xbox_pkt.thumb_lx - DEADZONE) / (32768.0f - DEADZONE) * 1.8f;
                gp_yaw_active = true;
            }

            // Con lăn trái (Left Stick Y): Điều khiển ĐỘ CAO (Cất cánh / Tăng ga / Hạ ga)
            if (latest_xbox_pkt.thumb_ly > DEADZONE) {
                gp_alt_vel = static_cast<float>(latest_xbox_pkt.thumb_ly - DEADZONE) / (32767.0f - DEADZONE) * 2.0f;
                gp_alt_active = true;
                req_takeoff = false;
                req_land = false;
            } else if (latest_xbox_pkt.thumb_ly < -DEADZONE) {
                gp_alt_vel = static_cast<float>(latest_xbox_pkt.thumb_ly + DEADZONE) / (32768.0f - DEADZONE) * 1.5f;
                gp_alt_active = true;
                req_takeoff = false;
            }

            // Con lăn phải (Right Stick Y & X): Tiến / Lùi / Trái / Phải
            float norm_ry = 0.0f;
            if (latest_xbox_pkt.thumb_ry > DEADZONE) {
                norm_ry = static_cast<float>(latest_xbox_pkt.thumb_ry - DEADZONE) / (32767.0f - DEADZONE);
            } else if (latest_xbox_pkt.thumb_ry < -DEADZONE) {
                norm_ry = static_cast<float>(latest_xbox_pkt.thumb_ry + DEADZONE) / (32768.0f - DEADZONE);
            }

            float norm_rx = 0.0f;
            if (latest_xbox_pkt.thumb_rx > DEADZONE) {
                norm_rx = static_cast<float>(latest_xbox_pkt.thumb_rx - DEADZONE) / (32767.0f - DEADZONE);
            } else if (latest_xbox_pkt.thumb_rx < -DEADZONE) {
                norm_rx = static_cast<float>(latest_xbox_pkt.thumb_rx + DEADZONE) / (32768.0f - DEADZONE);
            }

            // Đường cong lũy thừa Expo (0.35) theo tiêu chuẩn công nghiệp PX4 (MPC_XY_MAN_EXPO):
            // Quanh vị trí trung tâm cần lái cực kỳ êm dịu, dễ tinh chỉnh; khi gạt sâu sẽ bứt tốc mạnh mẽ!
            auto apply_stick_expo = [](float norm_input, float expo) -> float {
                float sign = (norm_input >= 0.0f) ? 1.0f : -1.0f;
                float abs_val = std::abs(norm_input);
                return sign * ((1.0f - expo) * abs_val + expo * (abs_val * abs_val * abs_val));
            };

            float raw_stick_vx =  apply_stick_expo(norm_ry, 0.35f) * max_speed_mps;
            float raw_stick_vy = -apply_stick_expo(norm_rx, 0.35f) * max_speed_mps;

            bool stick_pitch_touched = (std::abs(norm_ry) > 0.02f);
            bool stick_roll_touched  = (std::abs(norm_rx) > 0.02f);

            // Bộ định hình gia tốc và hãm trượt dừng êm ái (Braking Glide Shaper):
            // Triệt tiêu 100% hiện tượng khựng giật / nảy thân khi buông cần lái!
            static float s_manual_vx = 0.0f;
            static float s_manual_vy = 0.0f;
            const float a_accel = 5.0f; // m/s^2 (Gia tốc khi gạt cần - vọt nhanh, dứt khoát)
            const float a_brake = 2.2f; // m/s^2 (Gia tốc hãm khi buông cần - lướt dừng êm dịu như máy bay thật)
            const float dt_frame = 0.010f;

            // Trục Pitch (Tiến / Lùi)
            if (stick_pitch_touched) {
                if (raw_stick_vx > s_manual_vx) {
                    s_manual_vx = std::min(raw_stick_vx, s_manual_vx + a_accel * dt_frame);
                } else {
                    s_manual_vx = std::max(raw_stick_vx, s_manual_vx - a_accel * dt_frame);
                }
                gp_pitch_active = true;
            } else {
                // Khi buông cần lái: Cho drone trượt hãm tốc độ êm dịu về 0
                if (s_manual_vx > 0.0f) {
                    s_manual_vx = std::max(0.0f, s_manual_vx - a_brake * dt_frame);
                } else if (s_manual_vx < 0.0f) {
                    s_manual_vx = std::min(0.0f, s_manual_vx + a_brake * dt_frame);
                }
                // Duy trì điều khiển lái chủ động cho đến khi drone thực sự dừng hẳn (< 0.12 m/s)
                if (std::abs(s_manual_vx) > 0.04f || std::abs(g_vx) > 0.12f) {
                    gp_pitch_active = true;
                } else {
                    s_manual_vx = 0.0f;
                    gp_pitch_active = false;
                }
            }
            gp_vx = s_manual_vx;

            // Trục Roll (Trái / Phải)
            if (stick_roll_touched) {
                if (raw_stick_vy > s_manual_vy) {
                    s_manual_vy = std::min(raw_stick_vy, s_manual_vy + a_accel * dt_frame);
                } else {
                    s_manual_vy = std::max(raw_stick_vy, s_manual_vy - a_accel * dt_frame);
                }
                gp_roll_active = true;
            } else {
                if (s_manual_vy > 0.0f) {
                    s_manual_vy = std::max(0.0f, s_manual_vy - a_brake * dt_frame);
                } else if (s_manual_vy < 0.0f) {
                    s_manual_vy = std::min(0.0f, s_manual_vy + a_brake * dt_frame);
                }
                if (std::abs(s_manual_vy) > 0.04f || std::abs(g_vy) > 0.12f) {
                    gp_roll_active = true;
                } else {
                    s_manual_vy = 0.0f;
                    gp_roll_active = false;
                }
            }
            gp_vy = s_manual_vy;

            // Kiểm tra kích hoạt lộn 360° nếu đang trong cửa sổ 0.35s kể từ khi nhấn LB (hoặc đang giữ LB)
            double time_since_lb = std::chrono::duration<double>(now - last_lb_press_time).count();
            bool lb_window_open = lb_flip_armed && (time_since_lb <= 0.35 || (btns & XBOX_BTN_LB));
            if (time_since_lb > 0.35 && !(btns & XBOX_BTN_LB)) {
                lb_flip_armed = false;
            }

            if (lb_window_open && flip_phase == PHASE_IDLE) {
                FlipDirection detected_dir = FLIP_NONE;
                if (latest_xbox_pkt.thumb_rx < -16000) {
                    detected_dir = FLIP_LEFT;
                } else if (latest_xbox_pkt.thumb_rx > 16000) {
                    detected_dir = FLIP_RIGHT;
                } else if (latest_xbox_pkt.thumb_ry > 16000) {
                    detected_dir = FLIP_FRONT;
                } else if (latest_xbox_pkt.thumb_ry < -16000) {
                    detected_dir = FLIP_BACK;
                }

                if (detected_dir != FLIP_NONE) {
                    lb_flip_armed = false;
                    if (!is_armed) {
                        std::cout << "\n[⚠️ FLIP BỎ QUA] Drone chưa ARM động cơ!" << std::endl;
                    } else if (g_pos_z < 1.25f) {
                        std::cout << "\n[⚠️ FLIP TỪ CHỐI] Độ cao (" << std::fixed << std::setprecision(2) << g_pos_z 
                                  << "m) quá thấp! Hãy bay lên trên 1.5m để lộn an toàn." << std::endl;
                    } else {
                        flip_dir = detected_dir;
                        flip_phase = PHASE_POPUP;
                        flip_phase_start = now;
                        flip_passed_inverted = false;
                        flip_start_z = g_pos_z;

                        std::string dir_str;
                        if (flip_dir == FLIP_LEFT) dir_str = "LỘN TRÁI (Roll Left 360°)";
                        else if (flip_dir == FLIP_RIGHT) dir_str = "LỘN PHẢI (Roll Right 360°)";
                        else if (flip_dir == FLIP_FRONT) dir_str = "LỘN TỚI TRƯỚC (Front Flip 360°)";
                        else if (flip_dir == FLIP_BACK) dir_str = "LỘN VỀ SAU (Back Flip 360°)";

                        std::cout << "\n[🌀 ACRO FLIP 360°] KÍCH HOẠT: " << dir_str << "!" << std::endl;
                    }
                }
            }

            last_xbox_buttons = btns;
        }

        // Tự động kết thúc cất cánh khi đã lên độ cao ổn định (~1.85m)
        if (req_takeoff && g_pos_z >= 1.85f) {
            req_takeoff = false;
        }

        // 2. Đọc phím điều khiển từ bàn phím (Dự phòng song song)
        char key = read_key();
        if (key != 0) {
            switch (key) {
                case 'y': case 'Y':
                case 'q': case 'Q':
                    is_armed = !is_armed;
                    req_takeoff = false;
                    req_land = false;
                    send_camera_follow();
                    if (is_armed) {
                        log_event("KEYBOARD", std::string("Phím '") + key + "' -> ARM ĐỘNG CƠ (Quay không tải tại chỗ)");
                        std::cout << "\n[⚡ ARM] Đã nhận phím " << key << " -> ĐÃ ARM! Cánh quạt quay nhẹ tại chỗ. Nhấn W để cất cánh!" << std::endl;
                    } else {
                        log_event("KEYBOARD", std::string("Phím '") + key + "' -> DISARM ĐỘNG CƠ");
                        std::cout << "\n[🛑 DISARM] Đã nhận phím " << key << " -> ĐÃ DISARM! Động cơ ngừng quay." << std::endl;
                    }
                    break;
                case 'a': case 'A':
                    req_land = true;
                    req_takeoff = false;
                    log_event("KEYBOARD", "Phím 'A' -> HẠ CÁNH AN TOÀN");
                    std::cout << "\n[🛑 LAND] Đã nhận phím A -> HẠ CÁNH AN TOÀN!" << std::endl;
                    break;
                case 'f': case 'F':
                    send_camera_follow();
                    log_event("KEYBOARD", "Phím 'F' -> KHÓA CAMERA BÁM THEO DRONE");
                    std::cout << "\n[📷 CAMERA] Đã nhận phím F -> Tự động khóa góc nhìn bám theo drone!" << std::endl;
                    break;
                case 'r': case 'R':
                    last_lb_press_time = now;
                    lb_flip_armed = true;
                    std::cout << "\n[⚡ FLIP READY] Đã nhấn R! Nhấn J (Trái), L (Phải), I (Tới), K (Lui) trong 0.5s để lộn 360°!" << std::endl;
                    break;
                case 'w': case 'W':
                    alt_vel_cmd = 0.85f;
                    last_alt_key_time = now;
                    req_takeoff = false;
                    req_land = false;
                    break;
                case 's': case 'S':
                    alt_vel_cmd = -0.70f;
                    last_alt_key_time = now;
                    req_takeoff = false;
                    break;
                case 'U': case 'i': case 'I':
                    if (lb_flip_armed && flip_phase == PHASE_IDLE && is_armed && g_pos_z >= 1.25f) {
                        lb_flip_armed = false;
                        flip_dir = FLIP_FRONT;
                        flip_phase = PHASE_POPUP;
                        flip_phase_start = now;
                        flip_passed_inverted = false;
                        flip_start_z = g_pos_z;
                        std::cout << "\n[🌀 ACRO FLIP 360°] KÍCH HOẠT: LỘN TỚI TRƯỚC (Front Flip 360°)!" << std::endl;
                    } else {
                        target_vx_cmd = max_speed_mps;
                        last_pitch_key_time = now;
                        pitch_hits++;
                    }
                    break;
                case 'N': case 'k': case 'K':
                    if (lb_flip_armed && flip_phase == PHASE_IDLE && is_armed && g_pos_z >= 1.25f) {
                        lb_flip_armed = false;
                        flip_dir = FLIP_BACK;
                        flip_phase = PHASE_POPUP;
                        flip_phase_start = now;
                        flip_passed_inverted = false;
                        flip_start_z = g_pos_z;
                        std::cout << "\n[🌀 ACRO FLIP 360°] KÍCH HOẠT: LỘN VỀ SAU (Back Flip 360°)!" << std::endl;
                    } else {
                        target_vx_cmd = -max_speed_mps;
                        last_pitch_key_time = now;
                        pitch_hits++;
                    }
                    break;
                case 'L': case 'j': case 'J':
                    if (lb_flip_armed && flip_phase == PHASE_IDLE && is_armed && g_pos_z >= 1.25f) {
                        lb_flip_armed = false;
                        flip_dir = FLIP_LEFT;
                        flip_phase = PHASE_POPUP;
                        flip_phase_start = now;
                        flip_passed_inverted = false;
                        flip_start_z = g_pos_z;
                        std::cout << "\n[🌀 ACRO FLIP 360°] KÍCH HOẠT: LỘN TRÁI (Roll Left 360°)!" << std::endl;
                    } else {
                        target_vy_cmd = max_speed_mps;
                        last_roll_key_time = now;
                        roll_hits++;
                    }
                    break;
                case 'l':
                    if (lb_flip_armed && flip_phase == PHASE_IDLE && is_armed && g_pos_z >= 1.25f) {
                        lb_flip_armed = false;
                        flip_dir = FLIP_RIGHT;
                        flip_phase = PHASE_POPUP;
                        flip_phase_start = now;
                        flip_passed_inverted = false;
                        flip_start_z = g_pos_z;
                        std::cout << "\n[🌀 ACRO FLIP 360°] KÍCH HOẠT: LỘN PHẢI (Roll Right 360°)!" << std::endl;
                    } else {
                        target_vy_cmd = -max_speed_mps;
                        last_roll_key_time = now;
                        roll_hits++;
                    }
                    break;
                case 'z': case 'Z':
                    yaw_rate_cmd = 0.50f;
                    last_yaw_key_time = now;
                    break;
                case 'c': case 'C': case 'e': case 'E': case 'd': case 'D':
                    yaw_rate_cmd = -0.50f;
                    last_yaw_key_time = now;
                    break;
                case '1':
                    max_speed_mps = 1.0f;
                    std::cout << "\n[⚡ CHẾ ĐỘ] 1 - Chậm (1.0 m/s)" << std::endl;
                    break;
                case '2':
                    max_speed_mps = 2.5f;
                    std::cout << "\n[⚡ CHẾ ĐỘ] 2 - Tiêu chuẩn (2.5 m/s)" << std::endl;
                    break;
                case '3':
                    max_speed_mps = 5.0f;
                    std::cout << "\n[⚡ CHẾ ĐỘ] 3 - Tốc độ cao (5.0 m/s)" << std::endl;
                    break;
                case ' ':
                    is_armed = false;
                    req_takeoff = false;
                    req_land = false;
                    log_event("KEYBOARD", "Phím SPACE -> PHANH KHẨN CẤP / DISARM");
                    std::cout << "\n[⚠️ EMERGENCY] Phanh khẩn cấp / DISARM!" << std::endl;
                    break;
                case 'x': case 'X':
                    log_event("KEYBOARD", "Phím X -> YÊU CẦU THOÁT");
                    running = false;
                    break;
                case '8': {
                    auto_mode_enabled = true;
                    g_mavlink_bridge.set_auto_allowed(true);
                    float sx, sy, sz, syaw;
                    {
                        std::lock_guard<std::mutex> lock(g_odom_mutex);
                        sx = g_pos_x; sy = g_pos_y; sz = g_pos_z; syaw = g_yaw;
                    }
                    waypoint_nav.start_figure8(sx, sy, sz, syaw, f8_cfg);
                    send_camera_follow();
                    break;
                }
            }
        }

        // Kiểm tra thời gian nhả phím thích ứng (120ms khi đang giữ phím)
        double time_pitch = std::chrono::duration<double>(now - last_pitch_key_time).count();
        double time_roll  = std::chrono::duration<double>(now - last_roll_key_time).count();
        double time_alt   = std::chrono::duration<double>(now - last_alt_key_time).count();
        double time_yaw   = std::chrono::duration<double>(now - last_yaw_key_time).count();

        double pitch_to = (pitch_hits >= 2) ? 0.12 : 0.25;
        double roll_to  = (roll_hits >= 2)  ? 0.12 : 0.25;

        bool kb_pitch_active = (time_pitch <= pitch_to);
        if (!kb_pitch_active) pitch_hits = 0;

        bool kb_roll_active  = (time_roll  <= roll_to);
        if (!kb_roll_active)  roll_hits = 0;

        bool kb_alt_active = (time_alt <= 0.40);
        bool kb_yaw_active = (time_yaw <= 0.25);

        // Hợp nhất lệnh: Ưu tiên Tay cầm Xbox 360, sau đó đến Bàn phím
        bool pitch_active = gp_pitch_active || kb_pitch_active;
        float send_cmd_vx = gp_pitch_active ? gp_vx : (kb_pitch_active ? target_vx_cmd : 0.0f);

        bool roll_active  = gp_roll_active || kb_roll_active;
        float send_cmd_vy = gp_roll_active ? gp_vy : (kb_roll_active ? target_vy_cmd : 0.0f);

        bool alt_active   = gp_alt_active || kb_alt_active;
        float send_cmd_alt = gp_alt_active ? gp_alt_vel : (kb_alt_active ? alt_vel_cmd : 0.0f);

        bool yaw_active   = gp_yaw_active || kb_yaw_active;
        float send_cmd_yaw = gp_yaw_active ? gp_yaw_rate : (kb_yaw_active ? yaw_rate_cmd : 0.0f);



        // 3. Đóng gói SensorPacket (69 bytes) gửi sang ESP32
        SensorPacket send_pkt;
        memset(&send_pkt, 0, sizeof(send_pkt));
        send_pkt.header[0] = 0xAA;
        send_pkt.header[1] = 0x55;
        send_pkt.algo_mode = static_cast<uint8_t>(selected_algo);

        {
            std::lock_guard<std::mutex> lock(g_odom_mutex);
            send_pkt.x = g_pos_x;
            send_pkt.y = g_pos_y;
            send_pkt.z = g_pos_z;
            send_pkt.vx = g_vx;
            send_pkt.vy = g_vy;
            send_pkt.vz = g_vz;
            send_pkt.roll = g_roll;
            send_pkt.pitch = g_pitch;
            send_pkt.yaw = g_yaw;
            send_pkt.p = g_p;
            send_pkt.q = g_q;
            send_pkt.r = g_r;
        }

        send_pkt.cmd_vx = pitch_active ? send_cmd_vx : 0.0f;
        send_pkt.cmd_vy = roll_active  ? send_cmd_vy : 0.0f;
        send_pkt.cmd_alt_vel = alt_active ? send_cmd_alt : 0.0f;
        send_pkt.cmd_yaw_rate = yaw_active ? send_cmd_yaw : 0.0f;

        send_pkt.flags = 0;
        if (is_armed) send_pkt.flags |= CTRL_FLAG_ARMED;
        if (pitch_active) send_pkt.flags |= CTRL_FLAG_DRIVING_X;
        if (roll_active)  send_pkt.flags |= CTRL_FLAG_DRIVING_Y;
        if (alt_active)   send_pkt.flags |= CTRL_FLAG_ALT_ACTIVE;
        if (req_takeoff)  send_pkt.flags |= CTRL_FLAG_TAKEOFF;
        if (req_land)     send_pkt.flags |= CTRL_FLAG_LAND;

        // 2c. Nếu KHÔNG chạy cờ --auto, luôn giữ ở MANUAL và chặn can thiệp tự động
        if (!auto_mode_enabled && waypoint_nav.is_auto_active()) {
            waypoint_nav.cancel_auto_mode("Manual Mode Enforced");
        }

        // 2c-bis. Tự động khởi phát quỹ đạo số 8 nếu truyền cờ --figure8
        static bool s_fig8_started = false;
        if (figure8_autostart && !s_fig8_started && g_odom_connected) {
            double wait_s = std::chrono::duration<double>(now - loop_start).count();
            if (wait_s >= 0.6) {
                s_fig8_started = true;
                waypoint_nav.start_figure8(send_pkt.x, send_pkt.y, send_pkt.z, send_pkt.yaw, f8_cfg);
            }
        }

        // 2d. Xử lý điều khiển khi ở chế độ TỰ ĐỘNG (--auto):
        // Cho phép phi công can thiệp cần lái (Pilot Stick Override/Assist) mà KHÔNG hủy chế độ Auto hay đá QGC về Manual!
        static bool s_traj_session_done = false;
        static float s_hold_time_s = 0.0f;
        if (!is_armed) {
            s_traj_session_done = false;
            s_hold_time_s = 0.0f;
        }

        if (auto_mode_enabled && waypoint_nav.is_auto_active() && flip_phase == PHASE_IDLE) {
            auto nav_cmd = waypoint_nav.update(send_pkt.x, send_pkt.y, send_pkt.z, send_pkt.yaw,
                                               send_pkt.vx, send_pkt.vy, send_pkt.vz, 0.010f);

            // Trục X (Tiến / Lùi): Nếu phi công gạt cần -> Ưu tiên cần lái, nếu buông -> Theo Waypoint
            if (pitch_active) {
                send_pkt.cmd_vx = send_cmd_vx;
                send_pkt.flags |= CTRL_FLAG_DRIVING_X;
            } else {
                send_pkt.cmd_vx = nav_cmd.cmd_vx;
                if (nav_cmd.is_driving_x) send_pkt.flags |= CTRL_FLAG_DRIVING_X;
            }

            // Trục Y (Trái / Phải):
            if (roll_active) {
                send_pkt.cmd_vy = send_cmd_vy;
                send_pkt.flags |= CTRL_FLAG_DRIVING_Y;
            } else {
                send_pkt.cmd_vy = nav_cmd.cmd_vy;
                if (nav_cmd.is_driving_y) send_pkt.flags |= CTRL_FLAG_DRIVING_Y;
            }

            // Trục Z (Độ cao):
            if (alt_active) {
                send_pkt.cmd_alt_vel = send_cmd_alt;
                send_pkt.flags |= CTRL_FLAG_ALT_ACTIVE;
            } else {
                send_pkt.cmd_alt_vel = nav_cmd.cmd_alt_vel;
                if (nav_cmd.is_alt_active) send_pkt.flags |= CTRL_FLAG_ALT_ACTIVE;
            }

            // Trục Yaw:
            if (yaw_active) {
                send_pkt.cmd_yaw_rate = send_cmd_yaw;
            } else {
                send_pkt.cmd_yaw_rate = nav_cmd.cmd_yaw_rate;
            }

            if (nav_cmd.is_landing) req_land = true;
            if (nav_cmd.is_armed) {
                if (!is_armed) {
                    is_armed = true;
                    std::cout << "\n[🚀 AUTO ARM & TAKEOFF] Tự động ARM và bốc lên cất cánh!" << std::endl;
                }
                send_pkt.flags |= CTRL_FLAG_ARMED;
            }
            // Nếu đang cất cánh từ mặt đất (z < 0.8m) -> Bật cờ TAKEOFF để ESP32 chuyển ngay sang FLYING
            if (send_pkt.z < 0.80f && nav_cmd.cmd_alt_vel > 0.2f) {
                send_pkt.flags |= CTRL_FLAG_TAKEOFF;
            }

            // 2e. Ghi dữ liệu bám quỹ đạo (Trajectory Logging @ 50Hz)
            if (traj_logger.is_logging()) {
                static auto last_log_time = std::chrono::steady_clock::now();
                if (std::chrono::duration<double>(now - last_log_time).count() >= 0.020) {
                    last_log_time = now;
                    DroneUtils::TrajectoryLogEntry entry;
                    entry.time_s = std::chrono::duration<double>(now - traj_start_time).count();
                    entry.target_x = nav_cmd.target_x;
                    entry.target_y = nav_cmd.target_y;
                    entry.target_z = nav_cmd.target_z;
                    entry.target_yaw_rad = nav_cmd.target_yaw_rad;
                    entry.target_yaw_deg = nav_cmd.target_yaw_rad * 180.0f / static_cast<float>(M_PI);

                    entry.actual_x = send_pkt.x;
                    entry.actual_y = send_pkt.y;
                    entry.actual_z = send_pkt.z;
                    entry.actual_yaw_rad = send_pkt.yaw;
                    entry.actual_yaw_deg = send_pkt.yaw * 180.0f / static_cast<float>(M_PI);

                    entry.err_x = send_pkt.x - nav_cmd.target_x;
                    entry.err_y = send_pkt.y - nav_cmd.target_y;
                    entry.err_z = send_pkt.z - nav_cmd.target_z;
                    entry.err_dist_3d = std::sqrt(entry.err_x * entry.err_x + entry.err_y * entry.err_y + entry.err_z * entry.err_z);
                    float dyaw = send_pkt.yaw - nav_cmd.target_yaw_rad;
                    entry.err_yaw_deg = std::atan2(std::sin(dyaw), std::cos(dyaw)) * 180.0f / static_cast<float>(M_PI);

                    entry.actual_vx = send_pkt.vx;
                    entry.actual_vy = send_pkt.vy;
                    entry.actual_vz = send_pkt.vz;
                    entry.cmd_vx = send_pkt.cmd_vx;
                    entry.cmd_vy = send_pkt.cmd_vy;
                    entry.cmd_alt_vel = send_pkt.cmd_alt_vel;
                    entry.roll_deg = send_pkt.roll * 180.0f / static_cast<float>(M_PI);
                    entry.pitch_deg = send_pkt.pitch * 180.0f / static_cast<float>(M_PI);

                    entry.w0 = last_motor_w0;
                    entry.w1 = last_motor_w1;
                    entry.w2 = last_motor_w2;
                    entry.w3 = last_motor_w3;
                    entry.wp_seq = nav_cmd.target_wp_seq;
                    entry.nav_mode = static_cast<int>(waypoint_nav.get_nav_mode());
                    entry.target_roll_deg  = last_esp_roll;
                    entry.target_pitch_deg = last_esp_pitch;
                    entry.err_roll_deg     = entry.roll_deg - entry.target_roll_deg;
                    entry.err_pitch_deg    = entry.pitch_deg - entry.target_pitch_deg;

                    traj_logger.log(entry);
                    if (weights_file.is_open() && no_esp32) {
                        weights_file << std::fixed << std::setprecision(6) << entry.time_s;
                        for (int wi = 0; wi < 9; ++wi) weights_file << "," << local_fw.get_rl_wp(wi);
                        for (int wi = 0; wi < 9; ++wi) weights_file << "," << local_fw.get_rl_we(wi);
                        weights_file << "\n";
                    }
                }

                // Nếu đã hoàn thành toàn bộ lộ trình và đang ở chế độ HOLD khóa vị trí đích quá 3 giây:
                // Tự động chốt dữ liệu log và xuất báo cáo quỹ đạo chuẩn khoa học!
                if (waypoint_nav.get_nav_mode() == DroneControl::NavMode::HOLD) {
                    s_hold_time_s += 0.010f;
                    if (s_hold_time_s >= 3.0f && !s_traj_session_done) {
                        s_traj_session_done = true;
                        traj_logger.stop();
                        if (weights_file.is_open()) {
                            weights_file.flush();
                            weights_file.close();
                        }
                        std::cout << "\n[📊 TRAJECTORY] Đã khóa chốt vị trí đích ổn định! Tự động tạo đồ thị bám quỹ đạo..." << std::endl;
                        std::string plot_cmd = "python3 scripts/plot_trajectory.py \"" + traj_logger.get_latest_log_path() + "\" > /dev/null 2>&1 &";
                        int ret = system(plot_cmd.c_str());
                        (void)ret;
                        if (auto_exit) {
                            running = false;
                        }
                    }
                } else {
                    s_hold_time_s = 0.0f;
                }
            } else if (is_armed && send_pkt.z >= 0.5f && !s_traj_session_done) {
                // Tự động khởi tạo file log ngay khi drone rời mặt đất (tách riêng thư mục figure8 / trajectory)
                bool is_fig8 = (waypoint_nav.get_nav_mode() == DroneControl::NavMode::FIGURE8);
                std::string traj_dir = "logs/" + algo_log_subdir(selected_algo, is_iftsmc) + (is_fig8 ? "/figure8" : "/trajectory");
                traj_logger.start(traj_dir, is_fig8 ? "fig8" : "traj");
                traj_start_time = now;
            }
        } else {
            // Khi dừng chế độ auto (hoặc hoàn thành nhiệm vụ)
            if (traj_logger.is_logging()) {
                s_traj_session_done = true;
                traj_logger.stop();
                std::cout << "[📊 TRAJECTORY] Tự động tạo đồ thị phân tích bám quỹ đạo..." << std::endl;
                std::string plot_cmd = "python3 scripts/plot_trajectory.py \"" + traj_logger.get_latest_log_path() + "\" > /dev/null 2>&1 &";
                int ret = system(plot_cmd.c_str());
                (void)ret;
            }
        }

        if (flip_phase != PHASE_IDLE) {
            // Trong lúc lộn 360°, giữ trạng thái giả lập thăng bằng gửi sang ESP32
            // để bộ PID trong ESP32 không bị dội tích phân (anti-windup)
            send_pkt.roll = 0.0f;
            send_pkt.pitch = 0.0f;
            send_pkt.p = 0.0f;
            send_pkt.q = 0.0f;
            send_pkt.vx = 0.0f;
            send_pkt.vy = 0.0f;
            send_pkt.vz = 0.0f;
            send_pkt.z = flip_start_z;
            send_pkt.cmd_vx = 0.0f;
            send_pkt.cmd_vy = 0.0f;
            send_pkt.cmd_alt_vel = 0.0f;
            send_pkt.cmd_yaw_rate = 0.0f;
            send_pkt.flags = (is_armed ? (CTRL_FLAG_ARMED | CTRL_FLAG_DRIVING_X | CTRL_FLAG_DRIVING_Y) : 0);
            send_pkt.algo_mode = static_cast<uint8_t>(selected_algo);
        }

        send_pkt.checksum = compute_packet_checksum((uint8_t*)&send_pkt + 2, sizeof(send_pkt) - 3);

        static ControlAlgoMode esp_active_algo = selected_algo;
        auto apply_actuator_packet = [&](const ActuatorPacket& in_pkt) {
            if (flip_phase == PHASE_IDLE) {
                float w0_cmd = in_pkt.w0;
                float w1_cmd = in_pkt.w1;
                float w2_cmd = in_pkt.w2;
                float w3_cmd = in_pkt.w3;
                if (inject_disturbance && is_armed && send_pkt.z > 1.0f) {
                    double td = std::chrono::duration<double>(now - loop_start).count();
                    float d_r = 8.0f * std::sin(1.7f * td) + 4.0f * std::cos(3.3f * td);
                    float d_p = 7.5f * std::cos(1.3f * td) - 4.0f * std::sin(2.9f * td);
                    float d_y = 9.0f * std::sin(0.9f * td) + 4.5f * std::cos(2.1f * td);
                    float d_z = 5.0f * std::sin(0.7f * td);
                    w0_cmd = DroneMath::clamp(w0_cmd + d_r - d_p + d_y + d_z, 100.0f, 1000.0f);
                    w1_cmd = DroneMath::clamp(w1_cmd - d_r + d_p + d_y + d_z, 100.0f, 1000.0f);
                    w2_cmd = DroneMath::clamp(w2_cmd + d_r + d_p - d_y + d_z, 100.0f, 1000.0f);
                    w3_cmd = DroneMath::clamp(w3_cmd - d_r - d_p - d_y + d_z, 100.0f, 1000.0f);
                }
                gz::msgs::Actuators motor_msg;
                motor_msg.add_velocity(w0_cmd);
                motor_msg.add_velocity(w1_cmd);
                motor_msg.add_velocity(w2_cmd);
                motor_msg.add_velocity(w3_cmd);
                motor_pub.Publish(motor_msg);
                motor_pub_alt.Publish(motor_msg);
                last_motor_w0 = in_pkt.w0;
                last_motor_w1 = in_pkt.w1;
                last_motor_w2 = in_pkt.w2;
                last_motor_w3 = in_pkt.w3;

                g_vehicle_state.motor_speed_0.store(last_motor_w0);
                g_vehicle_state.motor_speed_1.store(last_motor_w1);
                g_vehicle_state.motor_speed_2.store(last_motor_w2);
                g_vehicle_state.motor_speed_3.store(last_motor_w3);
                g_vehicle_state.is_armed.store(is_armed);
            }
            rx_packets++;
            last_esp_pitch = in_pkt.target_pitch_deg;
            last_esp_roll  = in_pkt.target_roll_deg;
            esp_active_algo = static_cast<ControlAlgoMode>((in_pkt.status_flags >> 4) & 0x03);
        };

        if (no_esp32) {
            tx_packets++;
            ActuatorPacket local_pkt = local_fw.step(send_pkt, 0.010f);
            apply_actuator_packet(local_pkt);
        } else {
            ssize_t w_ret = write(serial_fd, (uint8_t*)&send_pkt, sizeof(send_pkt));
            if (w_ret > 0) tx_packets++;

            static bool warned_no_rx = false;
            if (!warned_no_rx && tx_packets >= 200 && rx_packets == 0) {
                warned_no_rx = true;
                std::cout << "\n[⚠ CẢNH BÁO] Đã gửi 200 gói tin (69 bytes) nhưng chưa thấy ESP32 phản hồi! "
                          << "Nếu chưa nạp code mới, hãy nạp firmware_esp32/firmware_esp32.ino lên ESP32 1 lần nhé."
                          << std::endl;
            }

            // 4. Đọc toàn bộ phản hồi ActuatorPacket từ ESP32 có trong bộ đệm Serial
            uint8_t read_buf[256];
            int bytes_read = 0;
            while ((bytes_read = read(serial_fd, read_buf, sizeof(read_buf))) > 0) {
                rx_buffer.insert(rx_buffer.end(), read_buf, read_buf + bytes_read);
            }

            // Tìm và giải mã gói tin ActuatorPacket (28 bytes)
            while (rx_buffer.size() >= sizeof(ActuatorPacket)) {
                if (rx_buffer[0] == 0x55 && rx_buffer[1] == 0xAA) {
                    ActuatorPacket in_pkt;
                    memcpy(&in_pkt, rx_buffer.data(), sizeof(ActuatorPacket));

                    uint8_t cs = compute_packet_checksum((uint8_t*)&in_pkt + 2, sizeof(ActuatorPacket) - 3);
                    if (cs == in_pkt.checksum) {
                        apply_actuator_packet(in_pkt);
                        rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + sizeof(ActuatorPacket));
                    } else {
                        rx_buffer.erase(rx_buffer.begin());
                    }
                } else {
                    rx_buffer.erase(rx_buffer.begin());
                }
            }
        }

        // 4b. Xử lý điều khiển động cơ khi đang thực hiện Acrobatic Flip 360°
        if (flip_phase != PHASE_IDLE) {
            double phase_elapsed = std::chrono::duration<double>(now - flip_phase_start).count();

            // Trích xuất góc Euler, Quaternion, độ cao và vận tốc từ Odometry
            float cur_roll, cur_pitch, cur_p, cur_q, cur_qw, cur_qx, cur_qy, cur_qz;
            float cur_z, cur_vz;
            {
                std::lock_guard<std::mutex> lock(g_odom_mutex);
                cur_roll = g_roll;
                cur_pitch = g_pitch;
                cur_p = g_p;
                cur_q = g_q;
                cur_qw = g_qw;
                cur_qx = g_qx;
                cur_qy = g_qy;
                cur_qz = g_qz;
                cur_z = g_pos_z;
                cur_vz = g_vz;
            }

            // Vector trục Z thân drone trong hệ tọa độ thế giới:
            // z_up = +1.0 (đứng thẳng cân bằng), 0.0 (nghiêng 90°), -1.0 (ngửa bụng hoàn toàn 180°)
            float z_up = 1.0f - 2.0f * (cur_qx * cur_qx + cur_qy * cur_qy);

            // Ghi nhận mốc đã lật qua điểm ngửa bụng (inverted)
            if (z_up < -0.20f) {
                flip_passed_inverted = true;
            }

            float fw0 = 0.0f, fw1 = 0.0f, fw2 = 0.0f, fw3 = 0.0f;

            if (flip_phase == PHASE_POPUP) {
                // Giai đoạn 1: Bật vọt lên lấy quán tính độ cao (~200ms @ 980 rad/s)
                // Cung cấp vận tốc leo ~+1.5m/s và đẩy drone lên +15cm trước khi lộn
                fw0 = fw1 = fw2 = fw3 = 980.0f;
                if (phase_elapsed >= 0.20) {
                    flip_phase = PHASE_ROTATING;
                    flip_phase_start = now;
                    flip_passed_inverted = false;
                }
            } else if (flip_phase == PHASE_ROTATING) {
                // Giai đoạn 2: Xoay lộn nhào chớp nhoáng
                // Khi drone chưa nghiêng quá 78° (z_up >= 0.20): đạp xoay cực nhanh (980 rad/s)
                // KHI ĐÃ NGỬA BỤNG (z_up < 0.20): CẮT TOÀN BỘ 4 ĐỘNG CƠ VỀ 0 rad/s!
                // Triệt tiêu 100% lực đẩy ép xuống đất lúc ngửa bụng, drone lộn qua đỉnh hoàn toàn theo quán tính cực nhanh (< 0.1s)
                const float W_KICK = 980.0f;

                if (z_up >= 0.20f && !flip_passed_inverted) {
                    if (flip_dir == FLIP_RIGHT) {
                        fw1 = fw2 = W_KICK;
                        fw0 = fw3 = 0.0f;
                    } else if (flip_dir == FLIP_LEFT) {
                        fw0 = fw3 = W_KICK;
                        fw1 = fw2 = 0.0f;
                    } else if (flip_dir == FLIP_FRONT) {
                        fw1 = fw3 = W_KICK;
                        fw0 = fw2 = 0.0f;
                    } else if (flip_dir == FLIP_BACK) {
                        fw0 = fw2 = W_KICK;
                        fw1 = fw3 = 0.0f;
                    }
                } else {
                    // ĐANG NGỬA BỤNG: TẮT HOÀN TOÀN CẢ 4 CÁNH (0 rad/s) để không sinh lực đẩy drone xuống đất!
                    fw0 = fw1 = fw2 = fw3 = 0.0f;
                }

                // Ghi nhận mốc đã lật qua điểm ngửa bụng (inverted)
                if (z_up < -0.20f) {
                    flip_passed_inverted = true;
                }

                // Điều kiện chuyển NGAY sang PHASE_RECOVERY (Điều khiển vòng kín PD):
                // Phải ĐÃ QUA ĐIỂM NGỬA BỤNG (flip_passed_inverted) và góc đang tiến sát lại trạng thái cân bằng (~75° còn lại)
                // KHÔNG DÙNG PHANH MỞ (OPEN-LOOP) để TUYỆT ĐỐI KHÔNG BỊ VĂNG SANG HƯỚNG ĐỐI DIỆN!
                bool trigger_recovery = false;
                if (flip_passed_inverted) {
                    if (flip_dir == FLIP_RIGHT && cur_roll >= -1.35f) {
                        trigger_recovery = true;
                    } else if (flip_dir == FLIP_LEFT && cur_roll <= 1.35f) {
                        trigger_recovery = true;
                    } else if ((flip_dir == FLIP_FRONT || flip_dir == FLIP_BACK) && z_up >= 0.25f) {
                        trigger_recovery = true;
                    }
                }

                // Giới hạn an toàn thời gian xoay (0.30s)
                if (trigger_recovery || phase_elapsed >= 0.30) {
                    flip_phase = PHASE_RECOVERY;
                    flip_phase_start = now;
                }
            } else if (flip_phase == PHASE_BRAKING) {
                // Dự phòng (chuyển ngay sang recovery)
                flip_phase = PHASE_RECOVERY;
                flip_phase_start = now;
            } else if (flip_phase == PHASE_RECOVERY) {
                // Giai đoạn 3: ĐIỀU KHIỂN VÒNG KÍN PD HÃM GÓC TỰ ĐỘNG & KHÓA CHẶT ĐỘ CAO
                // Thành phần D (-28.0 * rate) tự động ghì đứng vận tốc quay góc, khi rate về 0 thì lực hãm tự động tắt.
                // Thành phần P (-180.0 * angle) tự động kéo phẳng góc về đúng 0.0° mà KHÔNG BAO GIỜ BỊ QUÁ ĐÀ.
                float alt_deficit = std::max(0.0f, flip_start_z - cur_z);
                float vz_damping = (cur_vz < 0.0f) ? (-cur_vz * 60.0f) : 0.0f;
                float base_catch = 930.0f + DroneMath::clamp(alt_deficit * 350.0f + vz_damping, 0.0f, 65.0f);

                float p_term_roll  = -180.0f * cur_roll  - 28.0f * cur_p;
                float p_term_pitch = -180.0f * cur_pitch - 28.0f * cur_q;

                fw0 = DroneMath::clamp(base_catch - p_term_roll - p_term_pitch, 350.0f, 995.0f);
                fw1 = DroneMath::clamp(base_catch + p_term_roll + p_term_pitch, 350.0f, 995.0f);
                fw2 = DroneMath::clamp(base_catch + p_term_roll - p_term_pitch, 350.0f, 995.0f);
                fw3 = DroneMath::clamp(base_catch - p_term_roll + p_term_pitch, 350.0f, 995.0f);

                // Giữ đón ít nhất 220ms và chỉ nhả quyền điều khiển lại cho ESP32 khi góc đã phẳng (< 5°) và không còn rơi
                bool angle_level = (std::abs(cur_roll) <= 0.09f && std::abs(cur_pitch) <= 0.09f && std::abs(cur_p) <= 2.0f && std::abs(cur_q) <= 2.0f);
                bool catch_stable = (phase_elapsed >= 0.22 && angle_level && (cur_vz >= -0.10f || cur_z >= flip_start_z - 0.05f));
                if (catch_stable || phase_elapsed >= 0.38) {
                    flip_phase = PHASE_IDLE;
                    flip_dir = FLIP_NONE;
                    std::cout << "\n[✓ FLIP HOÀN TẤT] Lộn 360° chuẩn xác 1 vòng! Drone đứng vững thăng bằng." << std::endl;
                }
            }

            gz::msgs::Actuators flip_motor_msg;
            flip_motor_msg.add_velocity(fw0);
            flip_motor_msg.add_velocity(fw1);
            flip_motor_msg.add_velocity(fw2);
            flip_motor_msg.add_velocity(fw3);
            motor_pub.Publish(flip_motor_msg);
            motor_pub_alt.Publish(flip_motor_msg);
            last_motor_w0 = (fw0 + fw1 + fw2 + fw3) * 0.25f;
        }

        // Tự động ngắt động cơ và hoàn tất hạ cánh ngay khi drone vừa tiếp đất an toàn
        // Chân đáp tiếp xúc mặt sàn ở z <= 0.165m và giảm tốc rơi g_vz >= -0.12m/s, hoặc z <= 0.138m
        bool is_touchdown = req_land && (g_pos_z <= 0.138f || (g_pos_z <= 0.165f && g_vz >= -0.12f));
        if (is_touchdown) {
            req_land = false;
            is_armed = false;
            last_motor_w0 = 0.0f;
            gz::msgs::Actuators stop_motor_msg;
            stop_motor_msg.add_velocity(0.0f);
            stop_motor_msg.add_velocity(0.0f);
            stop_motor_msg.add_velocity(0.0f);
            stop_motor_msg.add_velocity(0.0f);
            motor_pub.Publish(stop_motor_msg);
            motor_pub_alt.Publish(stop_motor_msg);
            sound_mgr.stop();
            std::cout << "\n[✓ TIẾP ĐẤT] Máy bay đã tiếp đất an toàn -> Disarm & Ngắt động cơ tức thì." << std::endl;
        }

        // Cập nhật âm thanh động cơ (cất cánh phát start.mp3, bay lặp continue.mp3, hạ cánh giảm dần rồi tắt)
        sound_mgr.update(is_armed, req_land, g_pos_z, g_vz, last_motor_w0, 0.010f);

        // Ghi log định kỳ mỗi 5 giây vào hitl_bridge.log
        static auto last_stat_log_time = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now - last_stat_log_time).count() >= 5.0) {
            last_stat_log_time = now;
            std::string stat = "Alt=" + std::to_string(g_pos_z).substr(0, 4) +
                               "m, Tx/Rx=" + std::to_string(tx_packets) + "/" + std::to_string(rx_packets) +
                               ", UdpPkts=" + std::to_string(total_udp_packets) +
                               ", XboxConn=" + (xbox_connected ? "YES" : "NO") +
                               ", Armed=" + (is_armed ? "YES" : "NO");
            log_event("PERIODIC_STAT", stat);
        }

        // 5. Xác định trạng thái bay
        std::string status_str;
        if (flip_phase != PHASE_IDLE) {
            status_str = "🌀 FLIP 360°...";
        } else if (!is_armed) {
            status_str = auto_mode_enabled ? "DISARMED (Bấm Y để ARM / Chờ QGC)" : "DISARMED (Bấm Y để ARM)";
        } else if (auto_mode_enabled && waypoint_nav.is_auto_active()) {
            if (waypoint_nav.get_nav_mode() == DroneControl::NavMode::GUIDED) {
                status_str = "🎯 GUIDED (Click & Fly)";
            } else if (waypoint_nav.get_nav_mode() == DroneControl::NavMode::MISSION) {
                status_str = "🗺️ MISSION (WP " + std::to_string(waypoint_nav.get_current_seq() + 1) + "/" +
                             std::to_string(waypoint_nav.get_waypoint_count()) + ")";
            } else if (waypoint_nav.get_nav_mode() == DroneControl::NavMode::AUTO_LAND) {
                status_str = "🛬 AUTO LAND";
            } else if (waypoint_nav.get_nav_mode() == DroneControl::NavMode::FIGURE8) {
                status_str = "∞ FIGURE-8 (Vòng " + std::to_string(waypoint_nav.get_figure8_lap()) + "/" +
                             std::to_string(waypoint_nav.get_figure8_total_laps()) + ")";
            } else if (waypoint_nav.get_nav_mode() == DroneControl::NavMode::HOLD) {
                status_str = "⚓ ACTIVE HOLD";
            }
        } else if (last_motor_w0 < 300.0f) {
            status_str = "ARMED: QUAY TẠI CHỖ (Đẩy cần Z để bay)";
        } else if (req_land) {
            status_str = "HẠ CÁNH...";
        } else {
            status_str = auto_mode_enabled ? "ĐANG BAY [TỰ ĐỘNG CHỜ]" : "ĐANG BAY [THỦ CÔNG]";
        }

        // 5a. Phát Telemetry JSON sang Web Oscilloscope (50Hz = 20ms)
        if (osc_sock >= 0 && std::chrono::duration<double>(now - last_osc_broadcast_time).count() >= 0.020) {
            last_osc_broadcast_time = now;
            double sim_time = std::chrono::duration<double>(now - loop_start).count();
            char json_buf[512];
            int n = snprintf(json_buf, sizeof(json_buf),
                "{\"t\":%.3f,\"r\":%.2f,\"p\":%.2f,\"y\":%.2f,"
                "\"tr\":%.2f,\"tp\":%.2f,\"z\":%.3f,\"tz\":2.00,\"vz\":%.2f,\"vx\":%.2f,\"vy\":%.2f,"
                "\"w\":[%.1f,%.1f,%.1f,%.1f],\"rates\":[%.2f,%.2f,%.2f],"
                "\"arm\":%d,\"land\":%d,\"algo\":\"%s\",\"status\":\"%s\",\"tx\":%u,\"rx\":%u}",
                sim_time,
                DroneMath::rad2deg(g_roll), DroneMath::rad2deg(g_pitch), DroneMath::rad2deg(g_yaw),
                last_esp_roll, last_esp_pitch,
                g_pos_z, g_vz, g_vx, g_vy,
                last_motor_w0, last_motor_w1, last_motor_w2, last_motor_w3,
                DroneMath::rad2deg(g_p), DroneMath::rad2deg(g_q), DroneMath::rad2deg(g_r),
                is_armed ? 1 : 0, req_land ? 1 : 0, algo_mode_name(esp_active_algo, is_iftsmc), status_str.c_str(), tx_packets, rx_packets);
            if (n > 0 && n < (int)sizeof(json_buf)) {
                sendto(osc_sock, json_buf, n, 0, (struct sockaddr*)&osc_addr, sizeof(osc_addr));
            }
        }

        // 5b. In thông tin HUD giám sát terminal (30Hz)
        if (std::chrono::duration<double>(now - last_hud_time).count() >= 0.033) {
            last_hud_time = now;

            std::string pad_status;
            if (xbox_connected) {
                pad_status = "🎮 Xbox: ON (" + std::to_string(total_udp_packets) + " pkts)";
            } else if (total_udp_packets > 0) {
                pad_status = "🎮 Xbox: CHỜ TAY CẦM";
            } else {
                pad_status = "⌨️ Phím: ON (Chờ Xbox. Bấm Y/Q trên phím để bay)";
            }

            std::string qgc_status = g_mavlink_bridge.is_qgc_connected() ? "📡 QGC: ON" : "📡 QGC: Chờ";

            std::cout << "\r[⚡ HITL-ESP32] "
                      << "Algo: " << algo_mode_name(esp_active_algo, is_iftsmc) << " | "
                      << pad_status << " | "
                      << qgc_status << " | "
                      << "Alt: " << std::fixed << std::setprecision(2) << g_pos_z << "m | "
                      << "Roll: " << std::setw(5) << std::setprecision(1) << DroneMath::rad2deg(g_roll) << "° | "
                      << "Pitch: " << std::setw(5) << DroneMath::rad2deg(g_pitch) << "° | "
                      << "Mot: " << std::setw(4) << static_cast<int>(last_motor_w0) << " rad/s | "
                      << "Tx/Rx: " << tx_packets << "/" << rx_packets << " | "
                      << status_str << "   " << std::flush;
        }

        // Tần số gửi 100Hz (10ms)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (traj_logger.is_logging()) {
        traj_logger.stop();
        std::cout << "\n[📊 TRAJECTORY] Tự động xuất đồ thị bám quỹ đạo lần cuối..." << std::endl;
        std::string plot_cmd = "python3 scripts/plot_trajectory.py \"" + traj_logger.get_latest_log_path() + "\" > /dev/null 2>&1 &";
        int ret = system(plot_cmd.c_str());
        (void)ret;
    }
    if (weights_file.is_open()) {
        weights_file.flush();
        weights_file.close();
    }

    set_nonblocking_terminal(false);

    // Dừng MAVLink Gateway an toàn
    g_mavlink_bridge.shutdown();

    // Gửi lệnh dừng khẩn cấp trước khi thoát
    gz::msgs::Actuators stop_msg;
    for (int i = 0; i < 4; ++i) stop_msg.add_velocity(0.0f);
    motor_pub.Publish(stop_msg);
    motor_pub_alt.Publish(stop_msg);

    if (serial_fd >= 0) close(serial_fd);
    if (udp_sock >= 0) close(udp_sock);
    if (osc_sock >= 0) close(osc_sock);
    if (!auto_exit) {
        system("powershell.exe -NoProfile -Command \"Stop-Process -Name 'XboxBridge' -ErrorAction SilentlyContinue\" 2>/dev/null || pkill -f xbox_controller_bridge.exe 2>/dev/null || true");
    }

    log_event("SHUTDOWN", "Dừng cầu nối HITL an toàn.");
    if (g_log_file.is_open()) {
        g_log_file.close();
    }

    std::cout << "\n[!] Đã dừng cầu nối HITL an toàn." << std::endl;
    return 0;
}
