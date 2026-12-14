# Logistical-Robot

ROS 2 Humble workspace untuk final project **Logistical Robot** (tim 4 orang).

## Struktur Package

- `src/logistic_interfaces` (`ament_cmake`) — Kontrak bersama ROS 2 (`action/ExecuteMission.action`, `srv/GetRoute.srv`)
- `src/logistic_description` (`ament_cmake`) — Model robot (URDF), world Gazebo, models, dan konfigurasi RViz (Orang 1)
- `src/logistic_control` (`ament_python`) — Kontrol gerak, aktuator, dan sensor robot (Orang 2)
- `src/logistic_safety` (`ament_python`) — Sistem keamanan, deteksi rintangan, dan visualisasi safety (Orang 3)
- `src/logistic_navigation` (`ament_python`) — Routing graf gudang, mission manager, dan launch files (Orang 4)

## Kontrak Interface (`logistic_interfaces`)

### Action: `ExecuteMission.action`
- **Goal:** `string pickup_node`, `string dropoff_node`
- **Result:** `bool success`, `string message`, `float32 elapsed_sec`
- **Feedback:** `string current_node`, `string current_state`, `float32 progress_pct`

### Service: `GetRoute.srv`
- **Request:** `string start_node`, `string target_node`
- **Response:** `bool found`, `string[] path_nodes`, `string[] turn_actions`

## Cara Build

Pastikan ROS 2 Humble sudah di-source, lalu jalankan dari root repo:

```bash
colcon build --symlink-install
source install/setup.bash
```

Verifikasi interface:

```bash
ros2 interface show logistic_interfaces/action/ExecuteMission
ros2 interface show logistic_interfaces/srv/GetRoute
```

## Alur Kerja Git

Setelah *first commit* di `main`, setiap anggota tim membuat branch sendiri agar tidak saling menimpa:
- `feat/description`
- `feat/control`
- `feat/safety`
- `feat/navigation`
