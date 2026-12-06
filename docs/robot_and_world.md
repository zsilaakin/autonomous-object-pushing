# Robot modeli ve Gazebo dünyası (Kişi 1)

Stack: **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic** (ekipte herkes aynı yığını kullanır).

| Paket | Sorumlu | İçerik |
|---|---|---|
| `pushing_description` | Kişi 1 | Robot modeli (URDF/Xacro), Gazebo eklentileri ve sensörler |
| `pushing_simulation` | Kişi 1 | Arena dünyası (SDF), robotu doğurma, ros_gz_bridge |
| `pushing_navigation` | Kişi 2 | SLAM Toolbox, harita, AMCL, Nav2 |
| `pushing_mission` | Kişi 3 | Küp algılama, görev durum makinesi |

## Kurulum

```bash
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-tf2-tools \
  python3-colcon-common-extensions python3-rosdep
```

```bash
mkdir -p ~/cse412_ws/src && cd ~/cse412_ws/src
git clone https://github.com/zsilaakin/autonomous-object-pushing.git
cd ~/cse412_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

## Kişi 1: robot ve dünya

### 1. Robot modelini RViz'de gör (Gazebo'suz)

```bash
ros2 launch pushing_description display.launch.py
```

Açılan kaydırıcılarla tekerlekleri döndürebilirsin. Gövde turuncu, itici beyaz, LiDAR ve kamera siyah.

### 2. Arenada simülasyon

```bash
# Terminal 1
ros2 launch pushing_simulation sim.launch.py
# Terminal 2: klavyeyle sür (i ileri, , geri, j/l dön, k dur; q/z hız)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 3. Kontrol listesi (teslim kriteri)

- [ ] Gazebo'da arena açılıyor: 6 × 4 m, iç duvarlar x = -0.35 ve x = 0.90'da.
- [ ] Robot (-2.4, -1.4) noktasında +X yönüne bakarak doğuyor.
- [ ] Teleop ile robot ileri/geri gidiyor ve dönüyor (ters gidiyorsa haber ver).
- [ ] RViz'de LiDAR noktaları duvarların üstünde, küpler LiDAR'da görünmüyor (beklenen).
- [ ] RViz'deki Camera panelinde kamera görüntüsü var.
- [ ] Robot itince küpler kayıyor (static değiller).

Faydalı komutlar:

```bash
ros2 topic list                      # /scan /odom /cmd_vel /camera/image_raw ... olmalı
ros2 topic hz /scan                  # ~10 Hz
ros2 topic hz /camera/image_raw      # ~15 Hz
ros2 run tf2_tools view_frames       # frames.pdf -> rapordaki TF ağacı şekli
gz topic -l                          # Gazebo tarafındaki konular
```

## Ekibe arayüz bilgisi (Kişi 2 ve 3 için)

### Konular (ROS 2 tarafı)

| Konu | Tip | Yön |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → Gazebo |
| `/odom` | `nav_msgs/Odometry` | Gazebo → ROS |
| `/tf` (odom → base_link) | `tf2_msgs/TFMessage` | Gazebo → ROS |
| `/joint_states` | `sensor_msgs/JointState` | Gazebo → ROS |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo → ROS |
| `/camera/image_raw` | `sensor_msgs/Image` | Gazebo → ROS |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Gazebo → ROS |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo → ROS (herkes `use_sim_time: true`) |
| `/world_poses` | `tf2_msgs/TFMessage` | Gazebo gerçek model pozları, **yalnızca test/hakem için** |

### TF ağacı

```
odom → base_link → chassis_link
                 → left_wheel_link, right_wheel_link
                 → caster_link
                 → pusher_link
                 → lidar_link
                 → camera_link → camera_optical_link
```

`base_link` tekerlek aksı yüksekliğinde (zeminden 0.05 m). 2D çerçevelerde (odom/map) zemin z = -0.05.

### Ölçüler ve fizik değerleri

| Değer | Sayı |
|---|---|
| Gövde | 0.40 × 0.30 × 0.20 m, 3.0 kg, zeminden 0.03 m yukarıda |
| Tekerlek | çap 0.10 m, genişlik 0.04 m, aralarındaki mesafe 0.30 m, μ = 1.0 |
| Caster | küre r = 0.025 m, x = -0.15 m, sürtünmesiz |
| LiDAR | tarama düzlemi zeminden 0.25 m, 360 örnek, menzil 0.15–8 m, 10 Hz |
| Kamera | x = 0.21 m, zeminden 0.20 m, 0.12 rad aşağı eğik, 80° FOV, 640×480, 15 Hz |
| İtici | gövde önünde plaka + iki yan dudak (U), iç genişlik 0.24 m, zeminden 0.02–0.14 m |
| İtici ön yüzü | base_link'ten 0.22 m önde → küpe değdiğinde küp merkezi base_link'ten **0.31 m** önde |
| Hız sınırları | 0.8 m/s, 1.5 rad/s (DiffDrive eklentisinde) |
| Nav2 footprint önerisi | `[[0.30, 0.18], [0.30, -0.18], [-0.21, -0.18], [-0.21, 0.18]]` |
| Küp | 0.18 m kenar, 0.2 kg, μ = 0.5, dinamik |
| Hedef bölgeler | 0.60 × 0.60 m, yalnızca görsel, soluk renkli (kamera küple karıştırmasın diye) |

Sınır duvarları arena kenar çizgilerinin üstüne ortalandı (x = ±3, y = ±2), yani serbest alan
5.9 × 3.9 m. Dünyayı değiştirmek için `pushing_simulation/tools/generate_world.py` düzenlenip
yeniden üretilir.

## Kaynaklar

- ROS 2 Jazzy: https://docs.ros.org/en/jazzy/
- Gazebo Harmonic ROS 2 entegrasyonu: https://gazebosim.org/docs/harmonic/ros2_integration
- URDF / Xacro: https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/URDF-Main.html
