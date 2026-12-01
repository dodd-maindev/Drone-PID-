# Sổ tay Toàn bộ Lệnh chạy & Giải thích Chi tiết (Mọi Chế độ Drone HITL)

Thư mục làm việc mặc định trong WSL2 Ubuntu:
```bash
cd /mnt/c/Users/ASUS/Drone-PID-
```
*(Tất cả lệnh `./run.sh` ở gốc tự động gọi tiếp vào `scripts/run_hitl_launcher.sh` và tự động mở **Gazebo Sim**, **Web Oscilloscope `http://localhost:8088`**, **QGroundControl UDP `14550`** cùng cầu nối HITL tương ứng).*

---

## 1. Khởi chạy bằng Menu tương tác (`./run.sh`)

```bash
./run.sh
```
- **Ý nghĩa:** Mở menu hỏi tuần tự từng bước, phù hợp khi chưa nhớ tên cờ dòng lệnh:
  - **Bước 1 — Chọn Thuật toán / Chế độ bay (`[1-5]`):**
    1. **`1` (Mặc định):** Bay 1 Drone với thuật toán **ITSMC** (Integral Terminal Sliding Mode Control).
    2. **`2`:** Bay 1 Drone với thuật toán **RL Critic-Only + ESO** (Học tăng cường trực tuyến kết hợp bộ quan sát nhiễu ESO).
    3. **`3`:** Bay 1 Drone với bộ điều khiển **PID** cổ điển.
    4. **`4`:** Bay **Đội hình 4 Drone phân tán** (`Consensus + SMC + HGO`, Drone 1 chạy ESP32 HITL).
    5. **`5`:** **Light Show 50 Drone** (Kim cương 3D / Ngôi sao 5 cánh / Con rồng 3D uốn lượn / Vòng tròn, Drone 1 chạy ESP32 HITL).
  - **Bước 2 — Chọn Nguồn dữ liệu trạng thái (`[1-2]`):**
    1. **`1`:** Đọc thẳng **Gazebo World Odometry** (`/model/x500/odometry`), bỏ qua bộ lọc `StateEstimator` (không nhiễu cảm biến).
    2. **`2` (Mặc định):** Đọc **4 cảm biến có nhiễu thực tế** (`IMU + GPS/NavSat + Barometer + Magnetometer`) rồi ước lượng qua **`StateEstimator` (Kalman + Complementary Filter)**.

---

## 2. Ý nghĩa toàn bộ Cờ dòng lệnh (CLI Flags) của `./run.sh`

| Nhóm cờ | Cú pháp chính & bí danh | Ý nghĩa chi tiết |
|---|---|---|
| **Chọn chế độ / Thuật toán** | `--algo itsmc` (`itsmc`, `1`) | Chạy **1 Drone** dùng thuật toán **ITSMC** trên ESP32. |
| | `--algo rl` (`rl`, `2`, `critic`) | Chạy **1 Drone** dùng thuật toán **RL Critic-Only + ESO** trên ESP32. |
| | `--algo pid` (`pid`, `3`) | Chạy **1 Drone** dùng thuật toán **PID** cổ điển trên ESP32. |
| | `--formation` (`-f`, `--algo formation`, `--algo 4`) | Chạy **Đội hình 4 Drone phân tán** (`07_hitl_formation_bridge`, world `drone_formation_world.sdf`, mặc định Drone 1 dùng `ITSMC`). |
| | `--swarm50` (`-s50`, `--algo swarm50`, `--algo 5`) | Chạy **Light Show 50 Drone** (`08_hitl_swarm50_bridge`, world `drone_swarm50_world.sdf`, mặc định Drone 1 dùng `ITSMC`). |
| **Chế độ bay 1 Drone** | `--auto` (`-a`) | Bật quyền bay tự động cho 1 Drone (nhận Mission Waypoint / Guided Click & Fly từ QGroundControl). Không truyền cờ này = bay **Thủ công 100%**. |
| **Chế độ phần cứng ESP32** | `--no-esp32` | *(Dành cho `--formation` & `--swarm50`)* Không mở cổng Serial ESP32; cho **toàn bộ 4 hoặc 50 Drone chạy thuần trên PC** bằng C++ (`SMCHGOController`). |
| | `/dev/ttyUSB0`, `/dev/ttyACM0`, ... | Chỉ định thủ công cổng Serial nối với mạch ESP32 thay vì tự dò. |
| **Nguồn dữ liệu cảm biến** | `--sensor-ekf` (`--estimator`) *(Mặc định)* | Đọc 4 cảm biến thô (có nhiễu) qua `StateEstimator` (Kalman + Complementary Filter). |
| | `--world-odom` (`--no-estimator`) | Đọc tọa độ & vận tốc chuẩn từ Gazebo Odometry, không qua `StateEstimator` (dùng để test lý tưởng / đối chiếu). |
| | `--raw-sensor` | *(Chế độ 1 Drone)* Lấy dữ liệu thô tích hợp trực tiếp từ cảm biến, không qua Kalman/Complementary của `StateEstimator`. |
| **Đồ họa & Tiến trình Gazebo** | `--split` | Tách `gz sim -s` (server vật lý) và `gz sim -g` (cửa sổ GUI) thành 2 tiến trình riêng biệt. |
| | `--ogre1` | Ép Gazebo dùng engine đồ họa cũ `Ogre 1` (`--render-engine ogre`). *Lưu ý: trên WSLg + `gui.config` mặc định dễ trắng màn hình, chỉ dùng để chẩn đoán.* |
| | `--ogre2` *(Mặc định)* | Dùng engine `Ogre 2` chuẩn của Gazebo Harmonic. |
| | `--sw-render` | Ép render bằng CPU (`LIBGL_ALWAYS_SOFTWARE=1`, Mesa `llvmpipe`), bỏ qua GPU D3D12 (dự phòng khi driver GPU Windows lỗi). |

---

## 3. Lệnh chạy đầy đủ cho Từng Chế độ cụ thể

### A. Chế độ 1 Drone — Bay Thủ công (Xbox 360 / Bàn phím)

- **Chạy 1 Drone với ITSMC + Bộ lọc 4 cảm biến `StateEstimator` (khuyên dùng thực tế):**
  ```bash
  ./run.sh --algo itsmc --sensor-ekf
  ```
- **Chạy 1 Drone với RL Critic-Only + ESO + Bộ lọc 4 cảm biến `StateEstimator`:**
  ```bash
  ./run.sh --algo rl --sensor-ekf
  ```
- **Chạy 1 Drone với PID + Bộ lọc 4 cảm biến `StateEstimator`:**
  ```bash
  ./run.sh --algo pid --sensor-ekf
  ```
- **Chạy 1 Drone dùng tọa độ chuẩn Gazebo (không nhiễu cảm biến, phục vụ gỡ lỗi thuật toán):**
  ```bash
  ./run.sh --algo itsmc --world-odom
  ```
- **Chạy 1 Drone dùng cảm biến thô trực tiếp không qua Kalman (`--raw-sensor`):**
  ```bash
  ./run.sh --algo itsmc --raw-sensor
  ```

### B. Chế độ 1 Drone — Bay Tự động QGroundControl (`--auto`)

- **ITSMC bay Mission Waypoints / Guided (dùng `StateEstimator` thực tế):**
  ```bash
  ./run.sh --algo itsmc --auto --sensor-ekf
  ```
- **RL Critic-Only + ESO bay Mission Waypoints / Guided (để đo & so sánh bám quỹ đạo với ITSMC):**
  ```bash
  ./run.sh --algo rl --auto --sensor-ekf
  ```
- **PID bay Mission Waypoints / Guided:**
  ```bash
  ./run.sh --algo pid --auto --sensor-ekf
  ```
- **Bay tự động dùng Gazebo World Odometry chuẩn (không nhiễu):**
  ```bash
  ./run.sh --algo rl --auto --world-odom
  ```

### C. Chế độ Đội hình phân tán 4 Drone (`--formation`)

- **4 Drone với Drone 1 chạy ESP32 thật (`ITSMC`) + Drone 2, 3, 4 chạy `SMC+HGO` trên PC (qua 4x `StateEstimator` có nhiễu):**
  ```bash
  ./run.sh --formation
  ```
  *(Tương đương: `./run.sh --formation --sensor-ekf --algo itsmc`)*
- **4 Drone với Drone 1 chạy ESP32 thật dùng tọa độ chuẩn Gazebo (`--world-odom`, mượt nhất khi trình diễn):**
  ```bash
  ./run.sh --formation --world-odom
  ```
- **4 Drone mô phỏng thuần C++ không cần cắm mạch ESP32 (`--no-esp32`):**
  ```bash
  ./run.sh --formation --no-esp32 --world-odom
  ```
- **4 Drone ép Drone 1 trên ESP32 thử nghiệm thuật toán khác (`rl` hoặc `pid`):**
  ```bash
  ./run.sh --formation --algo rl
  ./run.sh --formation --algo pid
  ```

### D. Chế độ Light Show 50 Drone (`--swarm50`)

- **50 Drone X500 + đèn LED (trời chạng vạng): Drone 1 chạy ESP32 thật (`ITSMC` + `StateEstimator`), Drone 2–50 chạy 6-DOF C++:**
  ```bash
  ./run.sh --swarm50
  ```
- **50 Drone với Drone 1 dùng tọa độ chuẩn Gazebo (`--world-odom`):**
  ```bash
  ./run.sh --swarm50 --world-odom
  ```
- **50 Drone chạy thuần C++ không cần cắm mạch ESP32 (`--no-esp32`):**
  ```bash
  ./run.sh --swarm50 --no-esp32 --world-odom
  ```
- **50 Drone chỉ định rõ cổng ESP32 & thuật toán cho Drone 1:**
  ```bash
  ./run.sh --swarm50 /dev/ttyUSB0 --algo itsmc
  ```

---

## 4. Phím tắt & Điều khiển khi đang chạy mô phỏng

### Chế độ 1 Drone (`06_hitl_esp32_bridge`)
- **Tay cầm Xbox 360:**
  - `Y`: ARM / DISARM động cơ (ARM xong cánh quạt quay nhẹ tại chỗ `200 rad/s`).
  - `Stick trái ↑ / ↓`: Tăng / giảm ga độ cao (`↓ kịch sàn 1.5s` tự DISARM).
  - `Stick phải`: Bay Tiến / Lùi / Trái / Phải.
  - `Stick trái ↔` hoặc `X / B`: Xoay mũi Yaw.
  - `LB + Stick phải (Trái/Phải/Tới/Lui)` *(ở độ cao >= 1.5m)*: **Acro Flip 360°**.
  - `BACK`: Phanh khẩn cấp / DISARM.
- **Bàn phím Terminal:**
  - `Y` hoặc `Q`: ARM / DISARM.
  - `W` / `S`: Bay lên / Hạ xuống.
  - `I` / `K` / `J` / `L`: Tiến / Lui / Trái / Phải.
  - `U` / `O`: Xoay Yaw trái / phải.
  - `R` rồi nhấn `J` / `L` / `I` / `K` *(trong 0.5s)*: **Acro Flip 360°**.
  - `A`: Hạ cánh tự động (`Auto-Land`).
  - `F`: Khóa camera Gazebo bám theo Drone.
  - `SPACE`: Ngắt khẩn cấp / DISARM.

### Chế độ Đội hình 4 Drone (`07_hitl_formation_bridge`)
- Mới mở lên, cả **4 Drone nằm yên (`STANDBY`)** để bạn quan sát sẵn sàng trước khi bay:
  - **`1`**: Cả 4 Drone cùng cất cánh lên `5.0 m`, xếp đội hình **Kim cương** và bay vòng tròn bán kính `4.0 m`.
  - **`0`**: Cả 4 Drone hạ cánh an toàn về `STANDBY`.
  - **`Ctrl + C`**: Dừng cầu nối, tắt Gazebo, Web Oscilloscope và QGroundControl.

### Chế độ Light Show 50 Drone (`08_hitl_swarm50_bridge`)
- Mới mở lên, cả **50 Drone nằm yên theo lưới `5 × 10` (`STANDBY`)**, nhấn thẳng phím (không cần Enter cũng nhận):
  - **`1`**: Cất cánh & xếp hình **Kim cương 3D** (`DIAMOND`).
  - **`2`**: Biến hình mượt sang **Ngôi sao 5 cánh** (`STAR`).
  - **`3`**: Biến hình mượt sang **Con rồng Á Đông 3D uốn lượn** (`DRAGON` — đầu Đỏ, thân & cánh Vàng, vây & đuôi Cyan).
  - **`4`**: Biến hình mượt sang **Vòng tròn Thiên hà 2 tầng** (`RING`).
  - **`p`** (hoặc `P`): Tạm dừng / Tiếp tục chuyển động xoay & uốn lượn tại chỗ.
  - **`0`**: Hạ cánh cả 50 con (bay về đúng ô lưới trên cao trước rồi đáp thẳng xuống `STANDBY`).
  - **`Ctrl + C`**: Dừng mô phỏng, lưu log tại `logs/swarm50/trajectory/latest_swarm50.csv`.

---

## 5. Lệnh chuyển USB ESP32 (Windows ↔ WSL2)

- **Trên Windows (nháy đúp hoặc chạy CMD/PowerShell quyền Admin):**
  - `CHUYEN_SANG_HITL_WSL2.bat`: Gắn cổng USB mạch ESP32 từ Windows vào Ubuntu WSL2 (chạy trước khi `./run.sh`).
  - `CHUYEN_SANG_ARDUINO_NAP_CODE.bat`: Tháo USB mạch ESP32 khỏi WSL2 trả về Windows COM port để nạp firmware qua Arduino IDE / PlatformIO.
  - `CO_DINH_COM3_ESP32.bat`: Trợ giúp kiểm tra / cố định cổng COM cho ESP32 trên Windows.
- **Hoặc gọi trực tiếp từ trong terminal WSL2:**
  ```bash
  ./chuyen_sang_hitl.sh       # Gọi usbipd từ WSL2 để attach ESP32 sang Linux (/dev/ttyUSB0)
  ./chuyen_sang_arduino.sh    # Detach ESP32 khỏi WSL2 trả lại Windows nạp code
  ```

---

## 6. Lệnh Biên dịch C++, Sinh tài nguyên 50 Drone, Kiểm tra SDF & Đóng gói

- **Biên dịch toàn bộ các target (`06_hitl_esp32_bridge`, `07_hitl_formation_bridge`, `08_hitl_swarm50_bridge`):**
  ```bash
  cmake -S . -B build && cmake --build build -j$(nproc)
  ```
- **Biên dịch lẻ từng cầu nối & đồng bộ ra `bin/` và `DroneHITL/bin/`:**
  ```bash
  # Cầu nối 1 Drone
  cmake --build build --target 06_hitl_esp32_bridge -j$(nproc) \
    && cp build/06_hitl_esp32_bridge bin/ && cp build/06_hitl_esp32_bridge DroneHITL/bin/

  # Cầu nối 4 Drone
  cmake --build build --target 07_hitl_formation_bridge -j$(nproc) \
    && cp build/07_hitl_formation_bridge bin/ && cp build/07_hitl_formation_bridge DroneHITL/bin/

  # Cầu nối 50 Drone
  cmake --build build --target 08_hitl_swarm50_bridge -j$(nproc) \
    && cp build/08_hitl_swarm50_bridge bin/ && cp build/08_hitl_swarm50_bridge DroneHITL/bin/
  ```
- **Đồng bộ script launcher sau khi sửa `scripts/run_hitl_launcher.sh`:**
  ```bash
  cp scripts/run_hitl_launcher.sh DroneHITL/run.sh && chmod +x scripts/run_hitl_launcher.sh DroneHITL/run.sh
  ```
- **Tái tạo 4 mẫu X500+LED và world trời chạng vạng 50 Drone (tự động đồng bộ sang `DroneHITL/`):**
  ```bash
  python3 scripts/generate_swarm50_assets.py
  ```
- **Kiểm tra hợp lệ file `.sdf` mô hình & thế giới Gazebo:**
  ```bash
  SDF_PATH="/mnt/c/Users/ASUS/Drone-PID-/simulation/models:${HOME}/.gz/models" gz sdf -k simulation/worlds/drone_world.sdf
  SDF_PATH="/mnt/c/Users/ASUS/Drone-PID-/simulation/models:${HOME}/.gz/models" gz sdf -k simulation/worlds/drone_formation_world.sdf
  SDF_PATH="/mnt/c/Users/ASUS/Drone-PID-/simulation/models:${HOME}/.gz/models" gz sdf -k simulation/worlds/drone_swarm50_world.sdf
  ```
- **Đóng gói bản phân phối gọn nhẹ sang `DroneHITL/`:**
  ```bash
  ./package.sh
  ```

---

## 7. Lệnh Phân tích Quỹ đạo, Vẽ Đồ thị & Giám sát

- **Vẽ báo cáo quỹ đạo đơn (tạo `.svg`, `_report.html`, `.png` + in bảng RMSE / MAE / Max Error):**
  ```bash
  # Tự động tìm file log mới nhất, hoặc truyền đích danh file CSV từng thuật toán:
  python3 scripts/plot_trajectory.py
  python3 scripts/plot_trajectory.py logs/itsmc/trajectory/latest_trajectory.csv
  python3 scripts/plot_trajectory.py logs/critic/trajectory/latest_trajectory.csv
  python3 scripts/plot_trajectory.py logs/pid/trajectory/latest_trajectory.csv
  ```
- **Vẽ đồ thị so sánh 2 thuật toán trên cùng hệ trục (mặc định so sánh ITSMC vs RL Critic+ESO):**
  ```bash
  python3 scripts/compare_trajectories.py
  # Hoặc tùy chọn 2 file CSV bất kỳ cùng nhãn:
  python3 scripts/compare_trajectories.py \
    logs/itsmc/trajectory/latest_trajectory.csv \
    logs/pid/trajectory/latest_trajectory.csv \
    --label1 "ITSMC" --label2 "PID" --out-dir logs/trajectory
  ```
- **Vị trí lưu log CSV tự động:**
  - 1 Drone ITSMC: `logs/itsmc/trajectory/latest_trajectory.csv`
  - 1 Drone RL Critic+ESO: `logs/critic/trajectory/latest_trajectory.csv`
  - 1 Drone PID: `logs/pid/trajectory/latest_trajectory.csv`
  - 4 Drone Formation: `logs/formation/trajectory/latest_formation.csv`
  - 50 Drone Light Show: `logs/swarm50/trajectory/latest_swarm50.csv`
  *(Đều tự động đồng bộ bản sao sang thư mục tương ứng trong `DroneHITL/logs/...`)*
- **Chạy riêng Web Oscilloscope 3D (nếu muốn mở độc lập ngoài `./run.sh`):**
  ```bash
  python3 tools/web_oscilloscope/server.py --port 8088
  ```
  Sau đó mở trình duyệt tại `http://localhost:8088` (nhận UDP từ bridge ở cổng `9098`; QGroundControl nghe MAVLink UDP ở cổng `14550`).

---

## 8. Lệnh chạy trực tiếp Bridge nhị phân (Dành cho Debug / Chạy tay)

*(Phải mở sẵn Gazebo bằng `GZ_IP=127.0.0.1 GZ_PARTITION=drone_hitl gz sim -r <world.sdf>` trước khi gọi trực tiếp bridge)*

```bash
# Khởi động Gazebo thủ công với GPU D3D12 trên WSL2
GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  LD_LIBRARY_PATH="/usr/lib/wsl/lib:$LD_LIBRARY_PATH" QT_QPA_PLATFORM=xcb \
  GZ_SIM_RESOURCE_PATH="$PWD/simulation/models:$HOME/.gz/models" \
  GZ_IP=127.0.0.1 GZ_PARTITION=drone_hitl \
  gz sim -r simulation/worlds/drone_world.sdf

# Gọi trực tiếp từng bridge nhị phân:
GZ_IP=127.0.0.1 GZ_PARTITION=drone_hitl ./bin/06_hitl_esp32_bridge /dev/ttyUSB0 --algo itsmc --auto
GZ_IP=127.0.0.1 GZ_PARTITION=drone_hitl ./bin/07_hitl_formation_bridge /dev/ttyUSB0 --algo itsmc
GZ_IP=127.0.0.1 GZ_PARTITION=drone_hitl ./bin/08_hitl_swarm50_bridge /dev/ttyUSB0 --no-esp32 --world-odom
```

---

## 9. Lệnh Kiểm tra & Xử lý sự cố nhanh

```bash
# 1. Tắt đồng bộ giờ systemd-timesyncd nếu Gazebo bị khựng chu kỳ 5 giây trên WSL2
sudo systemctl disable --now systemd-timesyncd
dmesg | grep "Time jumped" | tail -n 5

# 2. Kiểm tra tốc độ thực (Real-Time Factor) & danh sách topic Gazebo đang chạy
GZ_IP=127.0.0.1 GZ_PARTITION=drone_hitl gz topic -e -t /stats -n 2 | grep real_time_factor
GZ_IP=127.0.0.1 GZ_PARTITION=drone_hitl gz topic -l | head -n 30

# 3. Kiểm tra dịch vụ set_pose_vector (chế độ 50 Drone)
GZ_IP=127.0.0.1 GZ_PARTITION=drone_hitl gz service -l | grep set_pose

# 4. Kiểm tra cổng Serial ESP32 & giải phóng tiến trình kẹt cổng
ls -la /dev/ttyUSB* /dev/ttyACM*
fuser -k /dev/ttyUSB0

# 5. Kiểm tra tăng tốc GPU RTX D3D12 trong WSL2
GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  LD_LIBRARY_PATH="/usr/lib/wsl/lib:$LD_LIBRARY_PATH" glxinfo -B | grep -E "Vendor|Device|Accelerated"
```
