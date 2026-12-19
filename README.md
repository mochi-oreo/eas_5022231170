# eas_5022231170

Package catkin ROS 1 Noetic untuk proyek EAS Sistem Robot Otonom (EE234755), Departemen Teknik Elektro ITS: robot patroli otonom TurtleBot3 Burger pada dunia simulasi Gazebo `turtlebot3_house`.

- Nama: Darvesh Valubia Nabel
- NRP: 5022231170
- Dosen: Ardiar Diandra Putra Suharsono S.T., M.T.

## Ringkasan Isi Package

- `scripts/mission_manager.py`: mengatur urutan titik patroli dari parameter YAML atau service `/start_patrol`, mengirim target ke `move_base` lewat `actionlib`, menangani retry dengan `clear_costmaps`, lalu kembali ke titik awal tanpa teleop.
- `scripts/safety_monitor.py`: membaca `/scan`, membuang jarak `inf`/`nan`, lalu memublikasikan jarak & sudut rintangan terdekat pada topik `/obstacle_status`.
- `scripts/patrol_metrics.py`: mencatat waktu, panjang lintasan `/amcl_pose` dan `/odom`, jarak rintangan terdekat ke `logs/mission_summary.json`, sekaligus mengirim `/patrol_path_amcl` dan `/patrol_waypoints_markers` untuk RViz.
- `scripts/pose_analysis.py`: skrip offline untuk Soal 5 (konversi quaternion ke yaw manual vs `tf.transformations.euler_from_quaternion`, perbandingan dengan `/amcl_pose`, serta plot lintasan berpanah arah di atas peta).
- `msg/ObstacleStatus.msg` & `srv/StartPatrol.srv`: custom message status rintangan dan custom service pemicu/pengganti daftar waypoint.
- `launch/eas_patrol.launch` & `launch/eas_mapping.launch`: berkas launch utama navigasi+misi dan berkas bantu pemetaan SLAM `gmapping`.
- `maps/map.pgm` & `maps/map.yaml`: peta `turtlebot3_house` hasil `gmapping`.
- `config/`: konfigurasi `patrol_points.yaml`, parameter costmap/DWA khusus pintu sempit (`inflation_radius: 0.40`), dan preset tampilan `patrol_rviz.rviz`.

*(Berkas `bags/mapping.bag` dan `bags/mission.bag` tidak masuk ke Git dan dibagikan lewat tautan Google Drive di laporan PDF.)*

## Instalasi dan Build (Ubuntu 20.04, ROS 1 Noetic)

Pasang dependensi ROS yang diperlukan:

```bash
sudo apt update
sudo apt install -y \
  ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
  ros-noetic-slam-gmapping ros-noetic-map-server ros-noetic-amcl \
  ros-noetic-move-base ros-noetic-dwa-local-planner ros-noetic-rqt-graph \
  python3-matplotlib python3-yaml python3-pil

echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
source ~/.bashrc
```

Clone ke catkin workspace lalu build:

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/mochi-oreo/eas_5022231170.git eas_5022231170
chmod +x ~/catkin_ws/src/eas_5022231170/scripts/*.py

cd ~/catkin_ws
catkin_make
source ~/catkin_ws/devel/setup.bash
```

## Cara Menjalankan

### 1. Pemetaan SLAM (Soal 3)

Jalankan pada terminal terpisah:

```bash
# Terminal 1: Gazebo
roslaunch turtlebot3_gazebo turtlebot3_house.launch

# Terminal 2: gmapping + RViz
roslaunch eas_5022231170 eas_mapping.launch

# Terminal 3: rekam rosbag pemetaan
mkdir -p ~/catkin_ws/src/eas_5022231170/bags
rosbag record --lz4 -O ~/catkin_ws/src/eas_5022231170/bags/mapping.bag /scan /odom /tf /tf_static

# Terminal 4: teleop (hanya untuk tahap pemetaan)
rosrun turtlebot3_teleop turtlebot3_teleop_key
```

Simpan peta sebelum menutup `gmapping`:

```bash
rosrun map_server map_saver -f ~/catkin_ws/src/eas_5022231170/maps/map
```

### 2. Misi Patroli Otonom Tanpa Teleop (Soal 4)

Seluruh lokalisasi (`map_server`, `amcl`), navigasi (`move_base`), dan 3 node misi dijalankan dengan satu perintah `roslaunch`:

```bash
# Terminal 1: Gazebo
roslaunch turtlebot3_gazebo turtlebot3_house.launch

# Terminal 2: rekam rosbag misi
rosbag record --lz4 -O ~/catkin_ws/src/eas_5022231170/bags/mission.bag \
  /odom /amcl_pose /scan /cmd_vel /tf /tf_static

# Terminal 3: jalankan navigasi + seluruh node misi (+ RViz opsional)
roslaunch eas_5022231170 eas_patrol.launch open_rviz:=true
```

Untuk mengganti titik patroli tanpa mengubah kode, edit `config/patrol_points.yaml` atau jalankan `eas_patrol.launch auto_start:=false` lalu panggil service `/start_patrol`:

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

### 3. Cek Grafik Node, Pohon TF, dan Analisis Pose (Soal 1 & 5)

```bash
# Saat sistem aktif:
rqt_graph
rosrun tf view_frames

# Analisis offline dari mission.bag:
python3 ~/catkin_ws/src/eas_5022231170/scripts/pose_analysis.py \
  --bag ~/catkin_ws/src/eas_5022231170/bags/mission.bag \
  --map ~/catkin_ws/src/eas_5022231170/maps/map.yaml \
  --patrol ~/catkin_ws/src/eas_5022231170/config/patrol_points.yaml \
  --out-dir ~/catkin_ws/src/eas_5022231170/docs \
  --samples 5
```
