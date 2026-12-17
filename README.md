# Logistical-Robot

Workspace **ROS 2 Jazzy + Gazebo Harmonic** (Ubuntu 24.04 / WSL2) untuk final project **Autonomous Logistical Robot** (tim 4 orang). Robot diff-drive (`logisticbot`) mengikuti garis lantai menggunakan OpenCV + PID, memfilter kecepatan secara dinamis berdasarkan LiDAR 2D untuk menghindari rintangan/pekerja, merencanakan rute terpendek pada graf gudang 48 node, serta mengangkat dan menurunkan palet secara fisik menggunakan aktuator lift prismatik.

---

## Struktur Package & Pembagian Peran

| Package | Build Type | Peran | Tanggung Jawab Utama |
|---|---|---|---|
| `src/logistic_interfaces` | `ament_cmake` | Bersama | Kontrak interface ROS 2 (`action/ExecuteMission.action`, `srv/GetRoute.srv`) |
| `src/logistic_description` | `ament_cmake` | Athar Bakhtiar Aziz (5025241136) | Model URDF/Xacro (`logisticbot`), Gazebo Harmonic world (`warehouse.sdf`), `ros_gz_bridge`, dan konfigurasi RViz2 |
| `src/logistic_control` | `ament_python` | Farrel Hasudungan Immanuel Limbong (5025241016) | Node OpenCV + PID line follower & deteksi persimpangan/marker kolom (`/cmd_vel_nav`), serta Service Server `/set_lift` |
| `src/logistic_safety` | `ament_python` | Muhammad Akhdan Alwaafy (5025241223) | Node `safety_monitor` (`qos_profile_sensor_data`) untuk zona Warning & Protection dinamis berbasis `/odom` dan Marker RViz2 |
| `src/logistic_navigation` | `ament_python` | Farras Abdurrazaq Ar-Rasyid (5025241091) | Peta topologi gudang (`warehouse_graph.yaml`), router Dijkstra (`/get_route`), Action Server `/execute_mission`, dan master launch file |

---

## Dependensi

### 1. Sistem & Runtime
- **OS:** Ubuntu 24.04 LTS (Native atau WSL2)
- **ROS 2:** ROS 2 **Jazzy Jalisco** (`ros-jazzy-desktop`)
- **Simulator:** Gazebo **Harmonic** (`ros-jazzy-ros-gz`)
- **Python:** Python 3.12+

### 2. Penjelasan Dependensi Paket
| Paket / Library | Kegunaan |
|---|---|
| `python3-colcon-common-extensions` | Build tool workspace ROS 2 (`colcon build`) |
| `ros-jazzy-ros-gz` (`ros_gz_sim`, `ros_gz_bridge`) | Menjalankan simulasi Gazebo Harmonic dan menjembatani topik Gazebo ↔ ROS 2 (`/clock`, `/cmd_vel`, `/odom`, `/tf`, `/scan`, `/downward_camera/image_raw`, `/joint_states`, `/lift_joint/cmd_pos`) |
| `ros-jazzy-xacro`, `ros-jazzy-robot-state-publisher`, `ros-jazzy-joint-state-publisher` | Kompilasi `robot.urdf.xacro` dan publikasi pohon transformasi TF2 robot |
| `ros-jazzy-rviz2` | Visualisasi model robot, TF2, LaserScan, zona safety dinamis (`/safety/zones`), dan tampilan kamera bawah |
| `ros-jazzy-cv-bridge`, `python3-opencv`, `python3-numpy` | Konversi `sensor_msgs/Image` ke OpenCV untuk segmentasi garis, deteksi persimpangan, dan deteksi marker kolom berwarna biru |
| `python3-yaml`, `python3-pytest` | Parsing file graf topologi `warehouse_graph.yaml` dan eksekusi unit test |

### 3. Instalasi Dependensi (Ubuntu 24.04 / WSL2)
Pastikan ROS 2 Jazzy sudah terpasang, lalu instal dependensi tambahan:

```bash
sudo apt update && sudo apt install -y \
  python3-colcon-common-extensions \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-rviz2 \
  ros-jazzy-cv-bridge \
  python3-opencv \
  python3-numpy \
  python3-yaml \
  python3-pytest
```

---

## Kontrak Interface & Arsitektur Topik

### Custom Interfaces (`logistic_interfaces`)
- **Action `/execute_mission` (`logistic_interfaces/action/ExecuteMission`)**
  - **Goal:** `string pickup_node`, `string dropoff_node`
  - **Result:** `bool success`, `string message`, `float32 elapsed_sec`
  - **Feedback:** `string current_node`, `string current_state`, `float32 progress_pct`
- **Service `/get_route` (`logistic_interfaces/srv/GetRoute`)**
  - **Request:** `string start_node`, `string target_node`
  - **Response:** `bool found`, `string[] path_nodes`, `string[] turn_actions`

### Topik & Service Integrasi Antar Node
| Topik / Service | Tipe | Publisher / Server | Subscriber / Client |
|---|---|---|---|
| `/downward_camera/image_raw` | `sensor_msgs/Image` | `ros_gz_bridge` / `mock_camera` | `line_follower`, RViz2 |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | `line_follower` | `safety_monitor` |
| `/cmd_vel` | `geometry_msgs/Twist` | `safety_monitor` | `ros_gz_bridge` (DiffDrive) |
| `/scan` | `sensor_msgs/LaserScan` | `ros_gz_bridge` / `mock_sensor` | `safety_monitor`, RViz2 |
| `/odom` | `nav_msgs/Odometry` | `ros_gz_bridge` | `line_follower`, `safety_monitor` |
| `/safety/state` & `/safety/zones` | `std_msgs/String`, `MarkerArray` | `safety_monitor` | `mission_manager`, RViz2 |
| `/nav/turn_command` | `std_msgs/String` | `mission_manager` | `line_follower` |
| `/line_follower/event` | `std_msgs/String` | `line_follower` | `mission_manager` |
| `/line_follower/debug_image` | `sensor_msgs/Image` | `line_follower` | RViz2 |
| `/set_lift` (Service) | `std_srvs/srv/SetBool` | `lift_controller` | `mission_manager` |
| `/lift_joint/cmd_pos` & `/joint_states` | `std_msgs/Float64`, `JointState` | `lift_controller` / `ros_gz_bridge` | `ros_gz_bridge` / `lift_controller` |

---

## Cara Build & Menjalankan Kode

### 1. Build Workspace
Jalankan dari root repository:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Verifikasi custom interface:
```bash
ros2 interface show logistic_interfaces/action/ExecuteMission
ros2 interface show logistic_interfaces/srv/GetRoute
```

### 2. Menjalankan Simulasi Penuh (Gazebo Harmonic + RViz2 + Semua Node)

> **Catatan:** Pastikan semua terminal menggunakan `ROS_DOMAIN_ID` yang sama (misalnya `export ROS_DOMAIN_ID=3`).

**Terminal 1 — Bring-up seluruh sistem (1 perintah):**
```bash
export ROS_DOMAIN_ID=3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch logistic_navigation system_bringup.launch.py use_mock:=false use_rviz:=true
```
*(Untuk mode headless tanpa GUI Gazebo: tambahkan `headless:=true use_rviz:=false`.)*

**Terminal 2 — Kirim misi otonom Loading & Unloading (`HOME -> A1 -> UNLOAD_1`):**
```bash
export ROS_DOMAIN_ID=3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 action send_goal /execute_mission logistic_interfaces/action/ExecuteMission \
  "{pickup_node: 'A1', dropoff_node: 'UNLOAD_1'}" --feedback
```
Node bay yang tersedia pada graf gudang:
- **Loading bays (kotak biru):** `A1`–`A5`, `B1`–`B5`, `C1`–`C5`, `D1`–`D5`
- **Unloading bays (rel hijau):** `UNLOAD_1`, `UNLOAD_2`, `UNLOAD_3`

**Pengujian Manual Service & Safety (opsional di Terminal 2):**
```bash
# Naikkan / turunkan lift prismatik secara langsung
ros2 service call /set_lift std_srvs/srv/SetBool "{data: true}"
ros2 service call /set_lift std_srvs/srv/SetBool "{data: false}"

# Uji perhitungan rute terpendek Dijkstra
ros2 service call /get_route logistic_interfaces/srv/GetRoute "{start_node: 'HOME', target_node: 'A1'}"
```
Untuk menguji **Dynamic Safety (Orang 3)** secara live, geser model `worker_obstacle` di GUI Gazebo ke jalur depan robot agar zona Warning (melambat) dan Protection (berhenti total) aktif dan terlihat di RViz2.

### 3. Menjalankan Mode Standalone / Mock (Tanpa Gazebo)
Setiap modul dapat diuji terpisah tanpa menjalankan Gazebo:

```bash
# Uji Orang 2 (Line Follower + Lift + Mock Camera)
ros2 launch logistic_control control_standalone.launch.py use_mock:=true

# Uji Orang 3 (Dynamic Safety Monitor + Mock LiDAR/Odom)
ros2 launch logistic_safety safety_standalone.launch.py use_mock:=true

# Uji Orang 4 (Route Planner + Mission Manager)
ros2 launch logistic_navigation navigation_standalone.launch.py
```

### 4. Menjalankan Unit Test
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
PYTHONPATH="$PWD/src/logistic_control:$PWD/src/logistic_navigation:$PYTHONPATH" \
  python3 -m pytest \
  src/logistic_control/test/test_vision_pid.py \
  src/logistic_navigation/test/test_graph_router.py \
  src/logistic_navigation/test/test_mission_state.py -v
```

---

## Screenshot & Hasil Simulasi

### 1. Lingkungan Gudang Gazebo Harmonic (`warehouse.sdf`)
Tampilan keseluruhan gudang dengan 20 bay loading (`A1`–`D5`, palet biru), 3 bay unloading (rel hijau di kiri bawah), jalur garis lantai beserta persimpangan, `logisticbot` di titik `HOME (0, 0)`, serta rintangan pekerja (`worker_obstacle`).

![Warehouse Gazebo Overview](docs/images/gazebo_warehouse_overview.png)

### 2. Pengangkatan Palet Secara Fisik di Bay `A1` (`/set_lift`)
Robot `logisticbot` masuk ke bawah palet biru `kotak_A1`, lalu aktuator `lift_joint` naik hingga `0.30 m` untuk mengangkat palet secara fisik di atas rel penyangga sebelum dibawa ke `UNLOAD_1`.

![Robot Lifting Pallet in Bay A1](docs/images/gazebo_robot_lifting.png)

### 3. Persepsi Kamera Bawah OpenCV + PID (`/line_follower/debug_image`)
Visualisasi debug langsung dari kamera bawah di Gazebo pada tiga fase utama: pelacakan garis PID (`err=-0.01`), deteksi persimpangan (`INTERSECTION`), dan deteksi marker biru pada bay (`COLUMN_MARKER`).

![OpenCV Line Follower Debug View](docs/images/opencv_line_follower_debug.png)

---

## Alur Kerja Git

Setiap anggota tim mengembangkan modul di branch masing-masing sebelum digabungkan ke `main`:
- `feat/description` (Athar Bakhtiar Aziz)
- `feat/control` (Farrel Hasudungan Immanuel Limbong)
- `feat223` / `feat/safety` (Muhammad Akhdan Alwaafy )
- `feat/navigation` (Farras Abdurrazaq Ar-Rasyid)
