# eas_5022231170

Package catkin ROS 1 Noetic untuk EAS Sistem Robot Otonom (EE234755), Departemen Teknik Elektro ITS. TurtleBot3 Burger berpatroli sendiri di dunia Gazebo `turtlebot3_house`: memetakan ruangan dengan `gmapping`, melokalisasi diri dengan AMCL, mengunjungi 4 titik di 4 ruangan berbeda, lalu pulang ke titik awal tanpa teleop.

- Nama: Darvesh Valubia Nabel (5022231170)
- Dosen: Ardiar Diandra Putra Suharsono S.T., M.T.
- Video demo: https://youtu.be/MvythdmFBb8
- Rosbag (`mapping.bag`, `mission.bag`): https://drive.google.com/drive/folders/1LBHnt6xNMq7p2mFIkU7yDVk0_uvUou6s

## Hasil Singkat

| Item | Nilai |
|---|---|
| Peta | 384 x 384 piksel, 0,05 m/piksel, origin [-10,0; -10,0; 0,0] |
| Waypoint tercapai | 5 dari 5 (4 titik patroli + titik awal), tanpa retry |
| Waktu misi | 196,64 s |
| Panjang lintasan | 36,68 m (`/amcl_pose`), 37,31 m (`/odom`) |
| Jarak terdekat ke rintangan | 0,257 m (12 kali `WARNING`, 1 kali `DANGER`) |
| Selisih `/odom` vs `/amcl_pose` | rata-rata 0,0788 m, maksimum 0,1687 m |
| `mapping.bag` | 327 s, 37.645 pesan, 4,5 MB |
| `mission.bag` | 207 s, 22.900 pesan, 2,9 MB |

Penjelasan lengkap ada di laporan PDF yang dikumpulkan di myITS Classroom.

## Isi Package

```
eas_5022231170/
├── CMakeLists.txt
├── package.xml
├── config/    patrol_points.yaml, parameter costmap dan DWA, patrol_rviz.rviz
├── launch/    eas_patrol.launch, eas_mapping.launch
├── maps/      map.pgm, map.yaml
├── msg/       ObstacleStatus.msg
├── srv/       StartPatrol.srv
├── scripts/   mission_manager.py, safety_monitor.py, patrol_metrics.py, pose_analysis.py
├── logs/      mission_summary.json
├── docs/      diagram, rqt_graph, frames.pdf, plot lintasan, screenshot RViz
└── bags/      mapping.bag, mission.bag (tidak di-commit, ada di Google Drive)
```

- `mission_manager.py`: membaca titik patroli dari `config/patrol_points.yaml` atau service `/start_patrol`, mengirim goal ke `move_base` lewat `actionlib`, memanggil `clear_costmaps` sebelum retry, lalu pulang ke titik awal.
- `safety_monitor.py`: membaca `/scan`, mencari pantulan terdekat, lalu menerbitkan `/obstacle_status` (`SAFE`, `WARNING` di bawah 0,55 m, `DANGER` di bawah 0,28 m, sektor `FRONT/LEFT/RIGHT/REAR/NONE`).
- `patrol_metrics.py`: menghitung waktu, panjang lintasan, dan jarak rintangan terdekat ke `logs/mission_summary.json`, serta menerbitkan jalur dan marker untuk RViz.
- `pose_analysis.py`: skrip offline Soal 5 (quaternion ke yaw manual vs `tf.transformations.euler_from_quaternion`, perbandingan dengan `/amcl_pose`, plot lintasan).
- `inflation_radius` di `config/costmap_common_params_burger.yaml` diturunkan dari 1,0 m ke 0,40 m (dengan `cost_scaling_factor: 6.0`) supaya robot bisa melewati pintu sempit.

## Build (Ubuntu 20.04, ROS 1 Noetic)

```bash
sudo apt update
sudo apt install -y \
  ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
  ros-noetic-slam-gmapping ros-noetic-map-server ros-noetic-amcl \
  ros-noetic-move-base ros-noetic-dwa-local-planner ros-noetic-rqt-graph \
  python3-matplotlib python3-yaml python3-pil

echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
source ~/.bashrc

mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/mochi-oreo/eas_5022231170.git
chmod +x eas_5022231170/scripts/*.py
cd ~/catkin_ws && catkin_make
source devel/setup.bash
```

## Menjalankan

### Pemetaan SLAM (Soal 3)

```bash
# Terminal 1
roslaunch turtlebot3_gazebo turtlebot3_house.launch
# Terminal 2
roslaunch eas_5022231170 eas_mapping.launch
# Terminal 3
mkdir -p ~/catkin_ws/src/eas_5022231170/bags
rosbag record --lz4 -O ~/catkin_ws/src/eas_5022231170/bags/mapping.bag /scan /odom /tf /tf_static
# Terminal 4 (teleop hanya untuk tahap ini)
rosrun turtlebot3_teleop turtlebot3_teleop_key
```

Simpan peta sebelum menutup `gmapping`:

```bash
rosrun map_server map_saver -f ~/catkin_ws/src/eas_5022231170/maps/map
```

Setelah itu pastikan baris `image:` di `maps/map.yaml` berisi `map.pgm` (path relatif).

### Patroli otonom (Soal 4)

```bash
# Terminal 1
roslaunch turtlebot3_gazebo turtlebot3_house.launch
# Terminal 2
rosbag record --lz4 -O ~/catkin_ws/src/eas_5022231170/bags/mission.bag \
  /odom /amcl_pose /scan /cmd_vel /tf /tf_static
# Terminal 3: map_server, amcl, move_base, dan 3 node misi dalam satu launch
roslaunch eas_5022231170 eas_patrol.launch open_rviz:=true
```

Argumen yang tersedia: `open_rviz`, `patrol_config`, `auto_start`, `start_delay`, `initial_pose_x/y/a` (bawaan -3,0; 1,0; 0,0).

Untuk mengganti titik patroli, edit `config/patrol_points.yaml`, atau jalankan dengan `auto_start:=false` lalu panggil service:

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

### Graf node, pohon TF, dan analisis pose (Soal 1 dan 5)

```bash
rqt_graph
rosrun tf view_frames

python3 ~/catkin_ws/src/eas_5022231170/scripts/pose_analysis.py \
  --bag ~/catkin_ws/src/eas_5022231170/bags/mission.bag \
  --map ~/catkin_ws/src/eas_5022231170/maps/map.yaml \
  --patrol ~/catkin_ws/src/eas_5022231170/config/patrol_points.yaml \
  --out-dir ~/catkin_ws/src/eas_5022231170/docs \
  --samples 5
```
