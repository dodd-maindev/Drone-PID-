#!/bin/bash
# ==============================================================================
#  🚁 DRONE HITL SIMULATOR - ONE CLICK RUN
# ==============================================================================
#  Yêu cầu: Gazebo Harmonic đã cài trên máy (sudo apt install gz-harmonic)
#  Chạy: ./run.sh hoặc double-click file này
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ "$(basename "$SCRIPT_DIR")" = "scripts" ]; then
    PROJECT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
else
    PROJECT_DIR="$SCRIPT_DIR"
fi

BRIDGE_BIN="$PROJECT_DIR/bin/06_hitl_esp32_bridge"
WORLD_SDF="$PROJECT_DIR/simulation/worlds/drone_world.sdf"

# Màu sắc
RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'
CYAN='\033[0;36m'; BOLD='\033[1m'; NC='\033[0m'

# Kiểm tra tham số dòng lệnh chế độ tự động (--auto hoặc -a) và thuật toán (--algo)
AUTO_FLAG=""
FIGURE8_FLAG=""
LAPS_FLAG=""
ESTIMATOR_FLAG=""
FORMATION_MODE=false
SWARM50_MODE=false
NO_ESP32_FLAG=""
ALGO_ARG=""
CLI_ESP_PORT=""
SPLIT_MODE=false
SW_RENDER=false
RENDER_ENGINE_CHOICE=""
RENDER_ENGINE_FLAG=""
while [ $# -gt 0 ]; do
    case "$1" in
        --auto|-a)
            AUTO_FLAG="--auto"
            ;;
        --figure8|--fig8|-8)
            FIGURE8_FLAG="--figure8"
            AUTO_FLAG="--auto"
            ;;
        --laps)
            if [ -n "$2" ]; then
                LAPS_FLAG="--laps $2"
                shift
            fi
            ;;
        --formation|-f)
            FORMATION_MODE=true
            ALGO_ARG="formation"
            ;;
        --swarm50|-s50)
            SWARM50_MODE=true
            ALGO_ARG="swarm50"
            ;;
        --no-esp32)
            NO_ESP32_FLAG="--no-esp32"
            ;;
        --no-estimator|--world-odom)
            ESTIMATOR_FLAG="--no-estimator"
            STATE_SOURCE_ARG="world"
            ;;
        --raw-sensor)
            ESTIMATOR_FLAG="--raw-sensor"
            STATE_SOURCE_ARG="raw"
            ;;
        --sensor-ekf|--estimator)
            ESTIMATOR_FLAG=""
            STATE_SOURCE_ARG="sensor"
            ;;
        --split)
            SPLIT_MODE=true
            ;;
        --sw-render)
            SW_RENDER=true
            ;;
        --ogre1)
            RENDER_ENGINE_CHOICE="ogre"
            ;;
        --ogre2)
            RENDER_ENGINE_CHOICE="ogre2"
            ;;
        --algo)
            if [ -n "$2" ]; then
                ALGO_ARG="$2"
                shift
            fi
            ;;
        --algo=*)
            ALGO_ARG="${1#*=}"
            ;;
        /dev/tty*)
            if [ -e "$1" ]; then
                CLI_ESP_PORT="$1"
            fi
            ;;
    esac
    shift
done

GAZEBO_PID=""
GUI_PID=""
OSC_PID=""

cleanup() {
    echo ""
    echo -e "${YELLOW}[*] Đang tắt tất cả...${NC}"
    if [ -n "$GUI_PID" ] && kill -0 "$GUI_PID" 2>/dev/null; then
        kill "$GUI_PID" 2>/dev/null
    fi
    if [ -n "$GAZEBO_PID" ] && kill -0 "$GAZEBO_PID" 2>/dev/null; then
        kill "$GAZEBO_PID" 2>/dev/null
        wait "$GAZEBO_PID" 2>/dev/null || true
    fi
    if [ -n "$OSC_PID" ] && kill -0 "$OSC_PID" 2>/dev/null; then
        kill "$OSC_PID" 2>/dev/null
    fi
    pkill -f "web_oscilloscope/server.py" 2>/dev/null || true
    pkill -f xbox_controller_bridge.exe 2>/dev/null || true
    pkill -9 -f 06_hitl_esp32_bridge 2>/dev/null || true
    pkill -9 -f 07_hitl_formation_bridge 2>/dev/null || true
    pkill -9 -f 08_hitl_swarm50_bridge 2>/dev/null || true
    # Giải phóng cưỡng bức mọi tiến trình đang giữ cổng Serial để kernel trả về ttyUSB0
    fuser -k /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || true
    powershell.exe -NoProfile -Command "Stop-Process -Name 'XboxBridge' -ErrorAction SilentlyContinue; Stop-Process -Name 'xbox_controller_bridge' -ErrorAction SilentlyContinue" 2>/dev/null || true
    
    # Tự động đóng QGroundControl khi tắt mô phỏng (chạy ngầm không chặn thoát)
    echo -e "${YELLOW}[*] Đang tắt QGroundControl...${NC}"
    ( powershell.exe -NoProfile -Command "Stop-Process -Name 'QGroundControl' -ErrorAction SilentlyContinue" </dev/null >/dev/null 2>&1 & )
    pkill -f -i qgroundcontrol 2>/dev/null || true

    echo -e "${GREEN}[✓] Đã tắt. Hẹn gặp lại!${NC}"
    exit 0
}
trap cleanup SIGINT SIGTERM

clear
echo -e "${CYAN}${BOLD}"
echo "╔══════════════════════════════════════════════════════════════╗"
echo "║            🚁 DRONE HITL SIMULATOR v1.0                    ║"
echo "║         Hardware-In-The-Loop Flight Controller              ║"
echo "╚══════════════════════════════════════════════════════════════╝"
echo -e "${NC}"

# Chọn thuật toán điều khiển chạy trên ESP32 (nếu chưa truyền qua --algo)
if [ -z "$ALGO_ARG" ]; then
    echo -e "${BOLD}╔══════════════════════════════════════════════════════════════╗${NC}"
    echo -e "${BOLD}║          CHỌN THUẬT TOÁN ĐIỀU KHIỂN TRÊN ESP32              ║${NC}"
    echo -e "${BOLD}╠══════════════════════════════════════════════════════════════╣${NC}"
    echo -e "║  ${CYAN}1.${NC} IFTSMC / ITSMC (Integral Fast Terminal Sliding Mode)  ║"
    echo -e "║  ${CYAN}2.${NC} RL Critic-Only + ESO (Học tăng cường trực tuyến)        ║"
    echo -e "║  ${CYAN}3.${NC} PID (Bộ điều khiển PID cổ điển)                        ║"
    echo -e "║  ${CYAN}4.${NC} 4-Drone Distributed Formation (Consensus + SMC + HGO)   ║"
    echo -e "║  ${CYAN}5.${NC} 50-Drone Light Show (Kim cương / Ngôi sao / Con rồng)   ║"
    echo -e "${BOLD}╚══════════════════════════════════════════════════════════════╝${NC}"
    while true; do
        read -r -p "Nhập lựa chọn [1-5] (Mặc định 1): " ALGO_CHOICE
        case "$ALGO_CHOICE" in
            ""|"1") ALGO_ARG="iftsmc"; break ;;
            "2")    ALGO_ARG="rl";     break ;;
            "3")    ALGO_ARG="pid";    break ;;
            "4")    ALGO_ARG="formation"; FORMATION_MODE=true; break ;;
            "5")    ALGO_ARG="swarm50";   SWARM50_MODE=true;   break ;;
            *)      echo -e "${RED}[!] Lựa chọn không hợp lệ. Vui lòng nhập 1, 2, 3, 4 hoặc 5.${NC}" ;;
        esac
    done
fi

case "$ALGO_ARG" in
    swarm50|SWARM50|5|dragon|lightshow)
        SWARM50_MODE=true
        FORMATION_MODE=false
        ALGO_ARG="itsmc"
        ALGO_LABEL="50-Drone Light Show (Kim cương / Ngôi sao / Rồng 3D + ESP32)"
        BRIDGE_BIN="$PROJECT_DIR/bin/08_hitl_swarm50_bridge"
        WORLD_SDF="$PROJECT_DIR/simulation/worlds/drone_swarm50_world.sdf"
        ;;
    formation|FORMATION|4|swarm)
        FORMATION_MODE=true
        ALGO_ARG="itsmc"
        ALGO_LABEL="4-Drone Distributed Formation (Consensus + SMC + HGO + ESP32 ITSMC)"
        BRIDGE_BIN="$PROJECT_DIR/bin/07_hitl_formation_bridge"
        WORLD_SDF="$PROJECT_DIR/simulation/worlds/drone_formation_world.sdf"
        ;;
    rl|RL|2|critic|rl_critic|rl-critic)
        ALGO_ARG="rl"
        ALGO_LABEL="RL Critic-Only + ESO (on_critic_only.m)"
        ;;
    pid|PID|3)
        ALGO_ARG="pid"
        ALGO_LABEL="PID (Classical PID Controller)"
        ;;
    iftsmc|IFTSMC)
        ALGO_ARG="iftsmc"
        ALGO_LABEL="IFTSMC (Integral Fast Terminal Sliding Mode Control)"
        ;;
    *)
        ALGO_ARG="itsmc"
        ALGO_LABEL="ITSMC (Integral Terminal Sliding Mode Control)"
        ;;
esac
echo -e "${GREEN}[✓] Đã chọn thuật toán ESP32: ${BOLD}$ALGO_LABEL${NC}"
echo ""

# Chọn nguồn dữ liệu trạng thái (nếu chưa truyền qua --no-estimator / --world-odom / --sensor-ekf)
if [ -z "${STATE_SOURCE_ARG:-}" ]; then
    echo -e "${BOLD}╔══════════════════════════════════════════════════════════════╗${NC}"
    echo -e "${BOLD}║          CHỌN NGUỒN DỮ LIỆU TRẠNG THÁI (STATE SOURCE)        ║${NC}"
    echo -e "${BOLD}╠══════════════════════════════════════════════════════════════╣${NC}"
    echo -e "║  ${CYAN}1.${NC} Drone World Odometry (Tọa độ chuẩn Gazebo, không qua EKF) ║"
    echo -e "║  ${CYAN}2.${NC} 4 Cảm biến + StateEstimator (IMU/GPS/Baro/Mag + Kalman)  ║"
    echo -e "${BOLD}╚══════════════════════════════════════════════════════════════╝${NC}"
    while true; do
        read -r -p "Nhập lựa chọn [1-2] (Mặc định 2): " SRC_CHOICE
        case "$SRC_CHOICE" in
            "1")
                ESTIMATOR_FLAG="--no-estimator"
                STATE_SOURCE_ARG="world"
                break
                ;;
            ""|"2")
                ESTIMATOR_FLAG=""
                STATE_SOURCE_ARG="sensor"
                break
                ;;
            *)
                echo -e "${RED}[!] Lựa chọn không hợp lệ. Vui lòng nhập 1 hoặc 2.${NC}"
                ;;
        esac
    done
fi

if [ "$STATE_SOURCE_ARG" = "world" ]; then
    STATE_SOURCE_LABEL="Drone World Odometry (/model/x500/odometry - không qua StateEstimator)"
elif [ "$STATE_SOURCE_ARG" = "raw" ]; then
    STATE_SOURCE_LABEL="4 Cảm biến THÔ TRỰC TIẾP (KHÔNG qua StateEstimator)"
else
    STATE_SOURCE_LABEL="4 Cảm biến thô + StateEstimator (Kalman + Complementary Filter)"
fi
echo -e "${GREEN}[✓] Đã chọn nguồn dữ liệu: ${BOLD}$STATE_SOURCE_LABEL${NC}"
echo ""

# Kiểm tra Gazebo
if ! command -v gz &>/dev/null; then
    echo -e "${RED}[✗] Gazebo Sim chưa cài! Chạy: sudo apt install gz-harmonic${NC}"
    read -p "Nhấn Enter để thoát..."
    exit 1
fi

# Kiểm tra binary
if [ ! -f "$BRIDGE_BIN" ]; then
    echo -e "${RED}[✗] Không tìm thấy binary: $BRIDGE_BIN${NC}"
    read -p "Nhấn Enter để thoát..."
    exit 1
fi

# Dọn dẹp triệt để các tiến trình cũ còn sót lại để cổng serial luôn trở về /dev/ttyUSB0
pkill -9 -f 06_hitl_esp32_bridge 2>/dev/null || true
fuser -k /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || true

# 1. Quản lý kết nối phần cứng từ Windows (WSL2)
if [ -d "/usr/lib/wsl" ] || grep -qi microsoft /proc/version 2>/dev/null; then
    if command -v powershell.exe &>/dev/null; then
        # Nếu tay cầm Xbox vô tình bị attach vào WSL qua usbipd, trả lại cho Windows
        # (Tay cầm Xbox cần ở trên Windows để dùng driver XInput mượt mà, không lag)
        for xhwid in "045e:028e" "045e:028f" "045e:02d1" "045e:02dd" "045e:02e3" "045e:02ea" "045e:0b12" "045e:0719"; do
            powershell.exe -NoProfile -Command "usbipd detach --hardware-id $xhwid" &>/dev/null || true
        done

        # Tự động tìm & attach ESP32 từ Windows qua usbipd nếu chưa có cổng serial nào đang kết nối
        if [ -z "$(ls /sys/class/tty/ttyUSB* /sys/class/tty/ttyACM* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null)" ]; then
            echo -e "${YELLOW}[*] Đang tự động quét tìm cổng ESP32 trên Windows qua usbipd...${NC}"
            
            # Kiểm tra xem usbipd đã cài trên Windows chưa
            if powershell.exe -NoProfile -Command "Get-Command usbipd -ErrorAction SilentlyContinue" | grep -qi "usbipd"; then
                powershell.exe -NoProfile -Command "
                    \$list = usbipd list
                    \$esp = \$list | Where-Object { \$_ -match 'CP210|CH34|CH910|FTDI|UART|Serial|Espressif' } | Select-Object -First 1
                    if (\$esp) {
                        \$parts = (\$esp.Trim() -split '\s+')
                        \$busid = \$parts[0]
                        Write-Host '[✓] Tìm thấy ESP32 trên Windows (BUSID:' \$busid ')'
                        if (\$esp -match 'Not shared') {
                            Write-Host '[*] Thiết bị chưa được chia sẻ. Đang yêu cầu cấp quyền Admin để bind...'
                            Start-Process usbipd -ArgumentList \"bind --busid \$busid\" -Verb RunAs -Wait
                            Start-Sleep -Seconds 1
                        }
                        usbipd attach --wsl --busid \$busid 2>\$null
                    } else {
                        \$hwids = @('10c4:ea60','10c4:ea70','10c4:ea80','1a86:7523','1a86:5523','1a86:7522','1a86:55d4','0403:6001','0403:6010','0403:6015','303a:1001','303a:0002','303a:1002','2341:0043')
                        foreach (\$h in \$hwids) {
                            usbipd attach --wsl --hardware-id \$h 2>\$null
                            if (\$LASTEXITCODE -eq 0) { break }
                        }
                    }
                "
                sleep 2
            else
                echo -e "${RED}[⚠] Windows chưa cài đặt 'usbipd-win'!${NC}"
                echo -e "${YELLOW}    Để ESP32 kết nối được vào WSL2, bạn hãy mở PowerShell trên Windows (Run as Administrator) và chạy:${NC}"
                echo -e "      ${CYAN}winget install --interactive --exact dorssel.usbipd-win${NC}"
            fi
        fi

        # Tự động kích hoạt Cầu nối Tay Cầm Xbox trên Windows (gửi trực tiếp tới WSL IP)
        XBOX_EXE="$PROJECT_DIR/bin/XboxBridge.exe"
        WSL_IP=$(ip -4 addr show eth0 2>/dev/null | grep -oP '(?<=inet\s)\d+(\.\d+){3}' || hostname -I | awk '{print $1}')
        [ -z "$WSL_IP" ] && WSL_IP="127.0.0.1"
        if [ -f "$XBOX_EXE" ]; then
            echo -e "${YELLOW}[*] Khởi động Cầu nối Tay cầm Xbox trên Windows...${NC}"
            # Sao chép sang C:\DroneHITL\XboxBridge.exe để tránh lỗi PowerShell chặn chạy file từ mạng UNC (\\wsl.localhost)
            mkdir -p /mnt/c/DroneHITL 2>/dev/null || true
            cp -f "$XBOX_EXE" /mnt/c/DroneHITL/XboxBridge.exe 2>/dev/null || true

            powershell.exe -NoProfile -Command "Stop-Process -Name 'XboxBridge' -ErrorAction SilentlyContinue; Stop-Process -Name 'xbox_controller_bridge' -ErrorAction SilentlyContinue" 2>/dev/null || true

            WIN_RUN_STATUS=$(powershell.exe -NoProfile -Command "
                \$exe = 'C:\DroneHITL\XboxBridge.exe'
                if (-not (Test-Path \$exe)) {
                    \$tempDir = Join-Path \$env:TEMP 'DroneHITL'
                    if (-not (Test-Path \$tempDir)) { New-Item -ItemType Directory -Path \$tempDir -Force | Out-Null }
                    \$exe = Join-Path \$tempDir 'XboxBridge.exe'
                    \$src = wslpath -w '$XBOX_EXE' 2>\$null
                    if (\$src) { Copy-Item -Path \$src -Destination \$exe -Force -ErrorAction SilentlyContinue }
                }
                if (Test-Path \$exe) {
                    # Khởi chạy cửa sổ console bình thường để người dùng theo dõi log trực tiếp trên màn hình Windows
                    Start-Process -FilePath \$exe -ArgumentList '$WSL_IP 9099'
                    Start-Sleep -Milliseconds 400
                    if (Get-Process -Name 'XboxBridge' -ErrorAction SilentlyContinue) {
                        Write-Output 'STARTED'
                    } else {
                        Write-Output 'NOT_RUNNING'
                    }
                } else {
                    Write-Output 'FILE_NOT_FOUND'
                }
            " 2>/dev/null | tr -d '\r\n')

            if [[ "$WIN_RUN_STATUS" == *"STARTED"* ]]; then
                echo -e "${GREEN}[✓] Cửa sổ Tay cầm Xbox đã mở trên màn hình Windows (kết nối tới $WSL_IP:9099)!${NC}"
                echo -e "${CYAN}    • Cửa sổ console trên Windows hiển thị trạng thái nút bấm trực tiếp${NC}"
                echo -e "${CYAN}    • File log Windows: C:\\DroneHITL\\XboxBridge.log | WSL: ./hitl_bridge.log${NC}"
            else
                echo -e "${YELLOW}[⚠] Trạng thái XboxBridge Windows: $WIN_RUN_STATUS${NC}"
                echo -e "${YELLOW}    Nếu tay cầm không nhận, hãy click trực tiếp file: C:\\DroneHITL\\XboxBridge.exe${NC}"
            fi
        fi
    fi
fi

ESP_PORT="$CLI_ESP_PORT"

# 2. Tự động dò tìm cổng ESP32 khả dụng thực tế:
# Kiểm tra mở cổng thực tế (os.open) để loại bỏ hoàn toàn các file node "ma" (stale node)
find_live_esp_port() {
    python3 -c "
import glob, os
# Ưu tiên các cổng mới cắm (số lớn hơn như ttyUSB1, ttyUSB2 trước)
ports = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'), reverse=True)
for p in ports:
    try:
        os.system(f'sudo chmod 666 {p} 2>/dev/null')
        fd = os.open(p, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        os.close(fd)
        print(p)
        break
    except Exception:
        pass
" 2>/dev/null
}

if [ -n "$NO_ESP32_FLAG" ]; then
    echo -e "${GREEN}[✓] Chế độ --no-esp32: Bỏ qua kết nối Serial ESP32, chạy mô phỏng điều khiển trực tiếp trên PC!${NC}"
elif [ -z "$ESP_PORT" ]; then
    for i in {1..12}; do
        ESP_PORT=$(find_live_esp_port)
        [ -n "$ESP_PORT" ] && break
        sleep 0.25
    done
fi

if [ -n "$NO_ESP32_FLAG" ]; then
    ESP_PORT=""
elif [ -n "$ESP_PORT" ]; then
    sudo chmod 666 "$ESP_PORT" 2>/dev/null || true
    if [ "$ESP_PORT" != "/dev/ttyUSB0" ] && [ ! -e "/dev/ttyUSB0" ]; then
        sudo ln -sf "$ESP_PORT" /dev/ttyUSB0 2>/dev/null || true
    fi
    echo -e "${GREEN}[✓] ESP32 đã kết nối và thông suốt: $ESP_PORT${NC}"
else
    echo -e "${YELLOW}[*] Đang thử kết nối lại qua tunnel USBIP...${NC}"
    "/mnt/c/Program Files/usbipd-win/usbipd.exe" detach --hardware-id 10c4:ea60 2>/dev/null || true
    "/mnt/c/Program Files/usbipd-win/usbipd.exe" detach --hardware-id 1a86:7523 2>/dev/null || true
    sleep 0.8
    "/mnt/c/Program Files/usbipd-win/usbipd.exe" attach --wsl --hardware-id 10c4:ea60 2>/dev/null || true
    "/mnt/c/Program Files/usbipd-win/usbipd.exe" attach --wsl --hardware-id 1a86:7523 2>/dev/null || true
    sleep 1.2
    ESP_PORT=$(find_live_esp_port)
    if [ -n "$ESP_PORT" ]; then
        echo -e "${GREEN}[✓] ESP32 đã kết nối và thông suốt: $ESP_PORT${NC}"
    else
        echo -e "${RED}[✗] Chưa tìm thấy cổng ESP32 trong WSL2!${NC}"
        echo -e "${YELLOW}════════════════════════════════════════════════════════════════${NC}"
        echo -e "${YELLOW}  HƯỚNG DẪN KẾT NỐI ESP32:${NC}"
        echo -e "  1. Rút cáp USB ESP32 ra cắm lại vào máy tính."
        echo -e "  2. Chạy: ${CYAN}CHUYEN_SANG_HITL_WSL2.bat${NC} (trên Windows) hoặc cắm lại cáp."
        echo -e "  3. Chạy lại: ${CYAN}./run.sh${NC}"
        echo -e "${YELLOW}════════════════════════════════════════════════════════════════${NC}"
        echo ""
        read -p "Nhấn Enter để thử lại hoặc Ctrl+C để thoát..."
        ESP_PORT=$(find_live_esp_port)
        [ -z "$ESP_PORT" ] && ESP_PORT="/dev/ttyUSB0"
    fi
fi

# Khởi động Gazebo
echo -e "${YELLOW}[*] Khởi động Gazebo Sim...${NC}"
export GZ_SIM_RESOURCE_PATH="$PROJECT_DIR/simulation/models:${HOME}/.gz/models"

# === TỰ ĐỘNG PHÁT HIỆN GPU ===
GPU_INFO=""
D3D12_OK=false

# Kiểm tra GPU Passthrough D3D12 trên WSL2 (chỉ kích hoạt nếu phần cứng và thư viện thực sự hoạt động)
if [ "$SW_RENDER" = false ] && grep -qi microsoft /proc/version 2>/dev/null && ([ -d "/usr/lib/wsl/lib" ] || [ -d "/dev/dri" ]); then
    sudo chmod 666 /dev/dri/* 2>/dev/null || true
    # Kiểm tra xem D3D12 có tạo được OpenGL context thực tế không (tránh crash Qt)
    if command -v glxinfo &>/dev/null && GALLIUM_DRIVER=d3d12 LD_LIBRARY_PATH="/usr/lib/wsl/lib:$LD_LIBRARY_PATH" glxinfo -B &>/dev/null; then
        export GALLIUM_DRIVER=d3d12
        export LD_LIBRARY_PATH="/usr/lib/wsl/lib:$LD_LIBRARY_PATH"
        export QT_QPA_PLATFORM=xcb
        D3D12_OK=true
        if command -v nvidia-smi &>/dev/null && nvidia-smi &>/dev/null; then
            export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
            NV_NAME=$(nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null | head -1 | xargs)
            GPU_INFO="WSL2 D3D12 GPU Passthrough ($NV_NAME)"
        else
            GPU_INFO="WSL2 D3D12 GPU Passthrough"
        fi
        echo -e "${GREEN}[✓] GPU: $GPU_INFO (Tăng tốc phần cứng D3D12)${NC}"
    fi
fi

if [ "$D3D12_OK" = false ]; then
    unset GALLIUM_DRIVER
    unset MESA_D3D12_DEFAULT_ADAPTER_NAME
    
    if [ "$SW_RENDER" = false ] && command -v nvidia-smi &>/dev/null && nvidia-smi &>/dev/null; then
        NV_NAME=$(nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null | head -1 | xargs)
        GPU_INFO="NVIDIA Native ($NV_NAME)"
        echo -e "${GREEN}[✓] GPU: $GPU_INFO${NC}"
    elif [ "$SW_RENDER" = false ] && lspci 2>/dev/null | grep -qi "AMD.*VGA\|Radeon"; then
        GPU_INFO="AMD $(lspci 2>/dev/null | grep -i 'vga\|3d' | grep -i amd | head -1 | sed 's/.*: //')"
        echo -e "${GREEN}[✓] GPU: $GPU_INFO${NC}"
    elif [ "$SW_RENDER" = false ] && lspci 2>/dev/null | grep -qi "Intel.*VGA\|Intel.*Graphics"; then
        GPU_INFO="Intel $(lspci 2>/dev/null | grep -i 'vga\|3d' | grep -i intel | head -1 | sed 's/.*: //')"
        echo -e "${GREEN}[✓] GPU: $GPU_INFO${NC}"
    else
        GPU_INFO="Mesa Software Rendering (llvmpipe)"
        export LIBGL_ALWAYS_SOFTWARE=1
        echo -e "${YELLOW}[ℹ] Chế độ render phần mềm — dùng $GPU_INFO${NC}"
    fi
fi

# Chọn Render Engine cho Gazebo (mặc định Ogre 2 khớp MinimalScene của Gazebo Harmonic để tránh màn hình trắng)
if [ "$RENDER_ENGINE_CHOICE" = "ogre" ]; then
    RENDER_ENGINE_FLAG="--render-engine ogre"
    echo -e "${YELLOW}[ℹ] Render Engine: Ogre 1 (theo tùy chọn --ogre1)${NC}"
elif [ "$RENDER_ENGINE_CHOICE" = "ogre2" ]; then
    RENDER_ENGINE_FLAG=""
    echo -e "${GREEN}[✓] Render Engine: Ogre 2 (theo tùy chọn --ogre2)${NC}"
else
    RENDER_ENGINE_FLAG=""
    echo -e "${GREEN}[✓] Render Engine: Ogre 2 (Mặc định Gazebo Harmonic)${NC}"
fi

# Ép gz-transport chạy trên loopback 127.0.0.1 (ngăn rớt gói dynamic_pose trên mạng ảo WSL2)
export GZ_IP=127.0.0.1
export GZ_PARTITION="drone_hitl"

if [ "$SPLIT_MODE" = true ]; then
    echo -e "${YELLOW}[*] Khởi động Gazebo Server (Headless)...${NC}"
    gz sim -s -r $RENDER_ENGINE_FLAG "$WORLD_SDF" &
    GAZEBO_PID=$!
    sleep 2
    echo -e "${YELLOW}[*] Khởi động Gazebo GUI riêng biệt...${NC}"
    gz sim -g $RENDER_ENGINE_FLAG &
    GUI_PID=$!
else
    gz sim -r $RENDER_ENGINE_FLAG "$WORLD_SDF" &
    GAZEBO_PID=$!
fi

# Chờ Gazebo sẵn sàng
for i in $(seq 1 30); do
    kill -0 "$GAZEBO_PID" 2>/dev/null || { echo -e "${RED}[✗] Gazebo crash!${NC}"; exit 1; }
    gz topic -l 2>/dev/null | grep -qE "/x500/odometry|imu_sensor/imu" && break
    sleep 1
done
echo -e "${GREEN}[✓] Gazebo đã sẵn sàng!${NC}"

# Tự động kích hoạt Camera bám theo Drone (góc nhìn thứ 3 - Follow Mode ở chế độ 1 drone)
if [ "$FORMATION_MODE" != true ] && [ "$SWARM50_MODE" != true ]; then
    (
        for i in $(seq 1 20); do
            sleep 1
            gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: 2, follow_target: {name: "x500", type: 2}, follow_offset: {x: -3.5, y: 0.0, z: 1.8}, follow_pgain: 0.08' &>/dev/null || true
        done
    ) &
fi

# Khởi động Trạm đo Oscilloscope & Telemetry Web (Cổng 8088)
OSC_SERVER="$PROJECT_DIR/tools/web_oscilloscope/server.py"

if [ -f "$OSC_SERVER" ]; then
    pkill -f "web_oscilloscope/server.py" 2>/dev/null || true
    python3 "$OSC_SERVER" --port 8088 &>/dev/null &
    OSC_PID=$!
    echo -e "${GREEN}[✓] Trạm đo Oscilloscope & Telemetry Web đã sẵn sàng: http://localhost:8088${NC}"
    # Tự động mở trình duyệt trên Windows
    if command -v powershell.exe &>/dev/null; then
        powershell.exe -NoProfile -Command "Start-Process 'http://localhost:8088'" 2>/dev/null || true
    fi
fi

# Khởi động Trạm điều khiển mặt đất QGroundControl (QGC)
QGC_WIN_EXE=""
for qpath in \
    "/mnt/c/Program Files/QGroundControl/bin/QGroundControl.exe" \
    "/mnt/c/Program Files/QGroundControl/QGroundControl.exe" \
    "/mnt/c/Program Files (x86)/qgroundcontrol/QGroundControl.exe" \
    "/mnt/c/Program Files (x86)/QGroundControl/QGroundControl.exe" \
    "/mnt/c/Users/ASUS/AppData/Local/Programs/QGroundControl/QGroundControl.exe"; do
    if [ -f "$qpath" ]; then
        QGC_WIN_EXE="$qpath"
        break
    fi
done

if [ -n "$QGC_WIN_EXE" ]; then
    echo -e "${YELLOW}[*] Khởi động Trạm mặt đất QGroundControl trên Windows...${NC}"
    WIN_QGC=$(wslpath -w "$QGC_WIN_EXE")
    ( cmd.exe /c start "" "$WIN_QGC" </dev/null >/dev/null 2>&1 ) &
    echo -e "${GREEN}[✓] QGroundControl đã mở trên màn hình Windows (UDP 14550)!${NC}"
elif command -v qgroundcontrol &>/dev/null; then
    echo -e "${YELLOW}[*] Khởi động QGroundControl Linux...${NC}"
    qgroundcontrol &>/dev/null &
    echo -e "${GREEN}[✓] QGroundControl Linux đã mở!${NC}"
fi

# Đồng bộ binary HITL Bridge mới nhất nếu có trong build/
if [ "$SWARM50_MODE" = true ]; then
    if [ -f "$PROJECT_DIR/build/08_hitl_swarm50_bridge" ]; then
        cp -u "$PROJECT_DIR/build/08_hitl_swarm50_bridge" "$BRIDGE_BIN" 2>/dev/null || true
    fi
elif [ "$FORMATION_MODE" = true ]; then
    if [ -f "$PROJECT_DIR/build/07_hitl_formation_bridge" ]; then
        cp -u "$PROJECT_DIR/build/07_hitl_formation_bridge" "$BRIDGE_BIN" 2>/dev/null || true
    fi
else
    if [ -f "$PROJECT_DIR/build/06_hitl_esp32_bridge" ]; then
        cp -u "$PROJECT_DIR/build/06_hitl_esp32_bridge" "$BRIDGE_BIN" 2>/dev/null || true
    fi
fi

# Hiển thị hướng dẫn
echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${CYAN}${BOLD}  🧠 THUẬT TOÁN ESP32: $ALGO_LABEL${NC}"
echo -e "${CYAN}${BOLD}  📡 NGUỒN DỮ LIỆU:   $STATE_SOURCE_LABEL${NC}"
if [ -n "$AUTO_FLAG" ]; then
    echo -e "${GREEN}${BOLD}  🤖 CHẾ ĐỘ BAY: TỰ ĐỘNG (--auto)${NC}"
    echo -e "     • QGroundControl: Được phép Guided (Click & Fly) & nạp Waypoints"
    echo -e "     • Gạt cần lái Xbox / Bàn phím bất kỳ lúc nào để lấy lại quyền lái thủ công"
else
    echo -e "${YELLOW}${BOLD}  🎮 CHẾ ĐỘ BAY: THỦ CÔNG THUẦN TÚY (Mặc định)${NC}"
    echo -e "     • Điều khiển 100% bằng tay cầm Xbox 360 / Bàn phím"
    echo -e "     • QGroundControl: Chỉ dùng giám sát Telemetry (không can thiệp lái)"
    echo -e "     • Mẹo: Muốn bật tính năng bay tự động, chạy: ${CYAN}./run.sh --auto${NC}"
fi
echo -e "${CYAN}────────────────────────────────────────────────────────────${NC}"
echo -e "${BOLD}  📊 TRẠM ĐO SÓNG & ĐIỀU KHIỂN:${NC}"
echo -e "    ${GREEN}✓ Web Oscilloscope:${NC} http://localhost:8088"
echo -e "    ${GREEN}✓ QGroundControl:${NC}   Kết nối tự động qua UDP 14550"
echo -e "${CYAN}────────────────────────────────────────────────────────────${NC}"
if [ "$SWARM50_MODE" = true ]; then
    echo -e "${BOLD}  🐉 ĐIỀU KHIỂN LIGHT SHOW 50 DRONE:${NC}"
    echo -e "    • ${GREEN}${BOLD}Phím [1]${NC} : Kim cương 3D (Diamond)"
    echo -e "    • ${GREEN}${BOLD}Phím [2]${NC} : Ngôi sao 5 cánh (Star)"
    echo -e "    • ${GREEN}${BOLD}Phím [3]${NC} : Con rồng 3D uốn lượn (Dragon)"
    echo -e "    • ${GREEN}${BOLD}Phím [4]${NC} : Vòng tròn Thiên hà (Galaxy Ring)"
    echo -e "    • ${CYAN}${BOLD}Phím [p]${NC} : Tạm dừng / Tiếp tục chuyển động xoay & uốn lượn"
    echo -e "    • ${YELLOW}${BOLD}Phím [0]${NC} : Hạ cánh cả 50 Drone về bãi (STANDBY)"
elif [ "$FORMATION_MODE" = true ]; then
    echo -e "${BOLD}  🛸 ĐIỀU KHIỂN ĐỘI HÌNH 4 DRONE:${NC}"
    echo -e "    • ${GREEN}${BOLD}Phím [1]${NC} : Cất cánh & xếp đội hình Kim cương (bay lên 5m)"
    echo -e "    • ${YELLOW}${BOLD}Phím [0]${NC} : Hạ cánh an toàn cả 4 Drone về Standby"
    echo -e "    • Ban đầu cả 4 Drone nằm yên (STANDBY) chờ bạn nhấn phím [1]"
else
    echo -e "${BOLD}  🎮 QUY TRÌNH ĐIỀU KHIỂN TAY CẦM XBOX 360:${NC}"
    echo -e "    1. Bấm ${BOLD}Y${NC}                  : ARM động cơ (quay nhẹ tại chỗ 200 rad/s)"
    echo -e "    2. Đẩy ${BOLD}Stick trái ↑${NC}     : Tăng ga cất cánh mượt mà"
    echo -e "    3. Kéo ${BOLD}Stick trái ↓${NC}     : Hạ cánh an toàn (chạm đất tự về Idle)"
    echo -e "    4. Giữ ${BOLD}Stick trái ↓ kịch sàn 1.5s${NC} (hoặc bấm Y): DISARM tắt máy"
    echo -e "    • Stick phải                 : Di chuyển (Tiến/Lùi/Trái/Phải)"
    echo -e "    • Stick trái ↔ hoặc X / B    : Xoay Yaw góc hướng"
    echo -e "    • Phím A                     : Hạ cánh tự động (Auto-Land)"
    echo -e "    • Phím BACK / SPACE          : Phanh khẩn cấp / DISARM"
    echo -e "    • LB + Stick phải            : LỘN NHÀO 360° (ACRO FLIP)"
    echo -e "    • Phím ${GREEN}${BOLD}[8]${NC}                   : Tự động bay Quỹ đạo Hình Số 8"
fi
echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${YELLOW}  Ctrl+C để tắt tất cả${NC}"
echo ""

# Chạy bridge với cờ chế độ & thuật toán đã chọn
if [ "$SWARM50_MODE" = true ] || [ "$FORMATION_MODE" = true ]; then
    "$BRIDGE_BIN" ${ESP_PORT:+"$ESP_PORT"} $ESTIMATOR_FLAG $NO_ESP32_FLAG --algo "$ALGO_ARG"
else
    "$BRIDGE_BIN" ${ESP_PORT:+"$ESP_PORT"} $AUTO_FLAG $FIGURE8_FLAG $LAPS_FLAG $ESTIMATOR_FLAG $NO_ESP32_FLAG --algo "$ALGO_ARG"
fi
cleanup
