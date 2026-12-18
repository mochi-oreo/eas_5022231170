# eas_5022231170: Robot Patroli Otonom TurtleBot3 Burger

Implementasi sistem navigasi dan patroli otonom untuk **TurtleBot3 Burger** pada simulasi Gazebo dunia `turtlebot3_house` (ROS 1 Noetic, Ubuntu 20.04) sebagai proyek Evaluasi Akhir Semester (EAS) mata kuliah **Sistem Robot Otonom (EE234755)**, Departemen Teknik Elektro, FTEIC ITS.

- **Nama:** Darvesh Valubia Nabel
- **NRP:** 5022231170
- **Dosen Pengampu:** Ardiar Diandra Putra Suharsono S.T., M.T.

---

## Fitur Utama

1. **Pemetaan SLAM (`gmapping`)**: Membangun peta okupansi `turtlebot3_house` (`maps/map.pgm` dan `maps/map.yaml`) serta merekam rosbag pemetaan (`mapping.bag`).
2. **Lokalisasi dan Navigasi Otonom**: Menjalankan `map_server`, `amcl`, `move_base` (Global Planner `NavfnROS` + Local Planner `DWAPlannerROS`), dan seluruh node misi dalam **satu perintah `roslaunch`**.
3. **Tiga Node Misi Buatan Sendiri**:
   - `mission_manager.py`: Mengelola urutan titik patroli dari parameter YAML atau service `/start_patrol`, mengirim goal ke `move_base` melalui `actionlib`, menangani pemulihan (*clear costmaps* + retry), dan mengembalikan robot ke titik awal tanpa teleop.
   - `safety_monitor.py`: Melakukan subscribe ke `/scan`, menyaring jarak valid LiDAR, dan memublikasikan status rintangan terdekat pada `/obstacle_status` (`eas_5022231170/ObstacleStatus`).
   - `patrol_metrics.py`: Melakukan subscribe ke `/amcl_pose`, `/odom`, `/obstacle_status`, dan `/patrol_status`, memublikasikan jalur (`/patrol_path_amcl`, `/patrol_path_odom`) serta penanda titik patroli (`/patrol_waypoints_markers`) untuk RViz, dan menyimpan ringkasan metrik ke `logs/mission_summary.json`.
4. **Custom Message dan Custom Service**:
   - `msg/ObstacleStatus.msg`: Jarak minimum, sudut azimuth, status deteksi, level keamanan (`SAFE`/`WARNING`/`DANGER`), dan sektor arah rintangan.
   - `srv/StartPatrol.srv`: Menerima daftar titik patroli baru (`geometry_msgs/Pose2D[]`), nama ruangan, dan opsi kembali ke titik awal tanpa mengubah kode.
5. **Analisis Pose Offline (`scripts/pose_analysis.py`)**: Mengonversi quaternion ke sudut yaw secara manual, memverifikasinya terhadap `tf.transformations.euler_from_quaternion`, serta memplot lintasan dan panah arah `/odom` vs `/amcl_pose` di atas peta hasil SLAM.

---

## Struktur Package

```text
eas_5022231170/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   ├── costmap_common_params_burger.yaml
│   ├── dwa_local_planner_params_burger.yaml
│   ├── global_costmap_params.yaml
│   ├── local_costmap_params.yaml
│   ├── move_base_params.yaml
│   ├── patrol_points.yaml
│   └── patrol_rviz.rviz
├── launch/
│   ├── eas_mapping.launch
│   └── eas_patrol.launch
├── maps/
│   ├── map.pgm
│   └── map.yaml
├── msg/
│   └── ObstacleStatus.msg
├── srv/
│   └── StartPatrol.srv
├── scripts/
│   ├── mission_manager.py
│   ├── safety_monitor.py
│   ├── patrol_metrics.py
│   └── pose_analysis.py
├── logs/
│   └── mission_summary.json
└── docs/
    ├── diagram_sense_think_act.png
    ├── frames.pdf
    ├── map_slam_result.png
    ├── rqt_graph.png
    ├── rviz_mission_path.png
    └── trajectory_odom_vs_amcl.png
```

*(Berkas `bags/mapping.bag` dan `bags/mission.bag` tidak dimasukkan ke Git melalui `.gitignore` dan dibagikan melalui tautan cloud pada laporan PDF.)*

---

## Prasyarat dan Instalasi

Platform yang diuji: **Ubuntu 20.04 LTS (WSL 2)** dengan **ROS 1 Noetic** dan **Gazebo 11**.

### 1. Instalasi Paket Dependensi ROS

```bash
sudo apt update
sudo apt install -y \
  ros-noetic-turtlebot3 \
  ros-noetic-turtlebot3-simulations \
  ros-noetic-slam-gmapping \
  ros-noetic-map-server \
  ros-noetic-amcl \
  ros-noetic-move-base \
  ros-noetic-dwa-local-planner \
  ros-noetic-rqt-graph \
  python3-matplotlib python3-yaml python3-pil
```

Tetapkan model TurtleBot3 secara permanen:

```bash
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
source ~/.bashrc
```

### 2. Clone dan Build Catkin Workspace

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/mochi-oreo/eas_5022231170.git eas_5022231170
chmod +x ~/catkin_ws/src/eas_5022231170/scripts/*.py

cd ~/catkin_ws
catkin_make
source ~/catkin_ws/devel/setup.bash
```

Untuk membuka dan memeriksa kode di VS Code (WSL):

```bash
code ~/catkin_ws/src/eas_5022231170
```

---

## Cara Menjalankan

### A. Tahap Pemetaan SLAM (Soal 3)

Buka 4 terminal terpisah (bisa menggunakan tab Integrated Terminal pada VS Code):

```bash
# Terminal 1: Jalankan dunia simulasi Gazebo
roslaunch turtlebot3_gazebo turtlebot3_house.launch

# Terminal 2: Jalankan SLAM gmapping dan RViz
roslaunch eas_5022231170 eas_mapping.launch

# Terminal 3: Rekam rosbag pemetaan
mkdir -p ~/catkin_ws/src/eas_5022231170/bags
rosbag record --lz4 -O ~/catkin_ws/src/eas_5022231170/bags/mapping.bag /scan /odom /tf /tf_static

# Terminal 4: Kendali manual teleop (hanya diperbolehkan pada tahap pemetaan)
rosrun turtlebot3_teleop turtlebot3_teleop_key
```

Setelah seluruh ruangan terpetakan, simpan peta sebelum menutup `gmapping`:

```bash
rosrun map_server map_saver -f ~/catkin_ws/src/eas_5022231170/maps/map
```

### B. Misi Patroli Otonom Tanpa Teleop (Soal 4)

Seluruh lokalisasi (`map_server`, `amcl`), navigasi (`move_base`), dan tiga node misi dijalankan dengan **satu perintah `roslaunch`** (Gazebo dan RViz dapat dijalankan terpisah, atau RViz otomatis dibuka dengan `open_rviz:=true`):

```bash
# Terminal 1: Jalankan Gazebo turtlebot3_house
roslaunch turtlebot3_gazebo turtlebot3_house.launch

# Terminal 2: Rekam rosbag misi penuh
rosbag record --lz4 -O ~/catkin_ws/src/eas_5022231170/bags/mission.bag \
  /odom /amcl_pose /scan /cmd_vel /tf /tf_static

# Terminal 3: Jalankan seluruh sistem navigasi dan node misi (satu roslaunch)
roslaunch eas_5022231170 eas_patrol.launch open_rviz:=true
```

*(Jika ingin membuka RViz pada terminal terpisah, jalankan `roslaunch eas_5022231170 eas_patrol.launch` lalu jalankan `rosrun rviz rviz -d $(rospack find eas_5022231170)/config/patrol_rviz.rviz`.)*

### C. Mengganti Titik Patroli Tanpa Mengubah Kode

1. **Melalui berkas YAML**: Ubah daftar koordinat pada `config/patrol_points.yaml` lalu jalankan ulang `eas_patrol.launch` (atau arahkan ke file lain lewat argumen `patrol_config:=/path/ke/file.yaml`).
2. **Melalui Custom Service `/start_patrol`** (misalnya saat menjalankan `roslaunch eas_5022231170 eas_patrol.launch auto_start:=false`):

```bash
rosservice call /start_patrol "{
  waypoints: [
    {x: -6.3, y: 3.2, theta: 1.57},
    {x: -6.4, y: -1.8, theta: -1.57},
    {x: 4.0, y: 1.2, theta: 0.0},
    {x: 6.1, y: -1.3, theta: -1.57}
  ],
  room_names: ['Ruang Kerja Barat Laut', 'Ruang Penyimpanan Barat Daya', 'Ruang Makan Timur Laut', 'Ruang Kafe Tenggara'],
  return_to_start: true,
  use_param_if_empty: false
}"
```

### D. Pengambilan Artefak Arsitektur (Soal 1)

Saat sistem sedang aktif berjalan:

```bash
rqt_graph
rosrun tf view_frames
```

### E. Analisis Pose dan Lintasan dari Rosbag (Soal 5)

```bash
python3 ~/catkin_ws/src/eas_5022231170/scripts/pose_analysis.py \
  --bag ~/catkin_ws/src/eas_5022231170/bags/mission.bag \
  --map ~/catkin_ws/src/eas_5022231170/maps/map.yaml \
  --patrol ~/catkin_ws/src/eas_5022231170/config/patrol_points.yaml \
  --out-dir ~/catkin_ws/src/eas_5022231170/docs \
  --samples 5
```

---

## Ringkasan Jalur Komunikasi ROS

| Jalur Komunikasi | Jenis | Tipe | Peran |
| :--- | :--- | :--- | :--- |
| `/scan` | Topic | `sensor_msgs/LaserScan` | Data jarak LiDAR 360 derajat dari Gazebo ke `amcl`, `move_base`, dan `safety_monitor` |
| `/odom` | Topic | `nav_msgs/Odometry` | Estimasi pose dan kecepatan odometri roda |
| `/amcl_pose` | Topic | `geometry_msgs/PoseWithCovarianceStamped` | Pose robot terlokalisasi pada frame `map` beserta kovariansi |
| `/cmd_vel` | Topic | `geometry_msgs/Twist` | Perintah kecepatan linear dan angular dari `move_base` ke penggerak diferensial |
| `/obstacle_status` | Topic (Custom) | `eas_5022231170/ObstacleStatus` | Jarak, sudut, sektor, dan tingkat bahaya rintangan terdekat secara kontinu |
| `/patrol_status` | Topic | `std_msgs/String` | Status progres misi dan hasil setiap titik patroli (JSON) ke `patrol_metrics` |
| `/patrol_path_amcl`, `/patrol_waypoints_markers` | Topic | `nav_msgs/Path`, `visualization_msgs/MarkerArray` | Visualisasi lintasan aktual dan penanda titik patroli di RViz |
| `/start_patrol` | Service (Custom) | `eas_5022231170/StartPatrol` | Memicu misi atau mengganti daftar titik patroli secara dinamis tanpa ubah kode |
| `/move_base/clear_costmaps` | Service | `std_srvs/Empty` | Membersihkan costmap saat terjadi kegagalan sebelum percobaan ulang goal |
| `/move_base` | Action | `move_base_msgs/MoveBaseAction` | Pengiriman goal navigasi asinkron dengan feedback progres, pembatalan, dan status akhir |
