
CSE412 / BYM412 Robotics — **Autonomous Object-Pushing Challenge**.
A differential-drive robot maps a fixed Gazebo arena with a 2D LiDAR and SLAM Toolbox, then uses
the saved map with Nav2. During the 8-minute mission it detects the red, green and blue cubes with
its camera and pushes each one into the target zone of the same colour, fully autonomously.

## Takım ve paketler

| Paket | Sorumlu | İçerik | Durum | Belge |
|---|---|---|---|---|
| `pushing_description` | Kişi 1 (Buğra) | Robot modeli (URDF/Xacro), Gazebo eklentileri, LiDAR, kamera, sabit itici | Tamam, test edildi | [docs/robot_and_world.md](docs/robot_and_world.md) |
| `pushing_simulation` | Kişi 1 (Buğra) | Arena dünyası (SDF), robotu başlangıç pozunda doğurma, ros_gz_bridge | Tamam, test edildi | [docs/robot_and_world.md](docs/robot_and_world.md) |
| `pushing_navigation` | Kişi 2 (Tuana) | SLAM Toolbox, kayıtlı harita, AMCL, Nav2 | Tamam, test edildi | [docs/slam_and_navigation.md](docs/slam_and_navigation.md) |
| `pushing_mission` | Kişi 3 (Sıla) | Kamera ile küp algılama, görev durum makinesi, itme | Kod hazır, Gazebo'da test edilecek | [docs/perception_and_mission.md](docs/perception_and_mission.md) |

## Yazılım sürümleri

| Bileşen | Sürüm |
|---|---|
| İşletim sistemi | Ubuntu 24.04.5 LTS (Noble), Windows üzerinde WSL2 |
| ROS 2 | Jazzy Jalisco (`ros-jazzy-desktop` 0.11.0) |
| Simülatör | Gazebo Sim (Harmonic) 8.15.0 |
| ROS–Gazebo köprüsü | `ros-jazzy-ros-gz` 1.0.25 |
| SLAM | `ros-jazzy-slam-toolbox` 2.8.5 |
| Navigasyon | `ros-jazzy-navigation2` 1.3.14 |

Şartnameye uygun olarak tek bir yığın kullanılır: **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**.
Humble/Fortress bileşenleriyle karıştırmayın.

## Kurulum

ROS 2 Jazzy deposunu ekledikten sonra
([resmi kurulum](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)):

```bash
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-cv-bridge ros-jazzy-tf2-tools \
  python3-opencv python3-numpy python3-yaml \
  python3-colcon-common-extensions python3-rosdep git
sudo rosdep init
rosdep update
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
```

**Windows (WSL2) kullananlar için:** Store'daki sade "Ubuntu" uygulaması artık 26.04 kuruyor.
Doğru sürüm için PowerShell'de `wsl --install -d Ubuntu-24.04` ve `wsl --set-default Ubuntu-24.04`
kullanın. "Windows özellikleri"nde **Sanal Makine Platformu**, **Linux için Windows Alt Sistemi**
ve **Windows Hiper Yöneticisi Platformu** açık olmalı.

## Derleme

```bash
mkdir -p ~/cse412_ws/src && cd ~/cse412_ws/src
git clone https://github.com/zsilaakin/autonomous-object-pushing.git
cd ~/cse412_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
echo "source ~/cse412_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## Çalıştırma

Her komut ayrı bir terminalde. Her denemeden önce simülasyonu yeniden başlatın ki küpler
başlangıç yerlerine dönsün.

### Simülasyon ve klavyeyle sürüş

```bash
ros2 launch pushing_simulation sim.launch.py            # Gazebo + robot + köprü + RViz
ros2 run teleop_twist_keyboard teleop_twist_keyboard    # i ileri, , geri, j/l dön, k dur, z yavaşlat
```

Robotu RViz'de Gazebo olmadan görmek için: `ros2 launch pushing_description display.launch.py`

### Haritalama (SLAM) — zamanlayıcıdan önce

```bash
ros2 launch pushing_simulation sim.launch.py
ros2 launch pushing_navigation slam.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Haritayı kaydetme, arena koordinatlarına hizalama ve temizleme adımları:
[docs/slam_and_navigation.md](docs/slam_and_navigation.md). Kayıtlı harita
`pushing_navigation/maps/arena.{yaml,pgm}` içinde.

### Navigasyon (Nav2) — zamanlayıcıdan önce

```bash
ros2 launch pushing_simulation sim.launch.py rviz:=false
ros2 launch pushing_navigation nav2.launch.py           # harita + AMCL + Nav2 + RViz
```

`Managed nodes are active` yazısını bekleyin. Başlangıç pozu (-2.4, -1.4, yaw 0) AMCL'e otomatik
verilir.

### Otonom görev (8 dakika)

```bash
ros2 launch pushing_simulation sim.launch.py rviz:=false
ros2 launch pushing_navigation nav2.launch.py           # "Managed nodes are active" bekleyin
ros2 launch pushing_mission mission.launch.py           # küp algılama + görev + hakem
```

Robot başlangıç pozundayken başlatın. Durum: `ros2 topic echo /mission/state`, teslimler:
`ros2 topic echo /referee/report`. Ayrıntılar: [docs/perception_and_mission.md](docs/perception_and_mission.md).
**Zamanlayıcı başladıktan sonra hiçbir elle komut, poz veya yazılım değişikliği yapılmaz.**

## Sistem özeti

```
Gazebo Harmonic (arena.sdf + robot)
  ├─ DiffDrive ──────────── /odom, /tf (odom → base_link)   ◄── /cmd_vel
  ├─ gpu_lidar ──────────── /scan        (tarama düzlemi zeminden 0.25 m)
  ├─ camera ─────────────── /camera/image_raw, /camera/camera_info
  └─ JointStatePublisher ── /joint_states → robot_state_publisher → /tf
         │ ros_gz_bridge (pushing_simulation/config/bridge.yaml)
         ▼
SLAM Toolbox ─► /map ─► map_saver ─► pushing_navigation/maps/arena.{yaml,pgm}
map_server + AMCL (map → odom) + Nav2 (NavigateToPose)
pushing_mission: kamera ile küp algılama + görev durum makinesi ─► Nav2 hedefleri, /cmd_vel
```

TF ağacı: `map → odom → base_link → {chassis_link, left_wheel_link, right_wheel_link,
caster_link, pusher_link, lidar_link, camera_link → camera_optical_link}`

Koordinatlar: `map` çerçevesi = şartnamedeki arena çerçevesi (orijin arena merkezi, +X sağ,
+Y yukarı). Küpler x = -1.6'da (kırmızı y = 1.2, yeşil 0, mavi -1.2), hedefler x = 2.35'te.

## Depo yapısı

```
autonomous-object-pushing/
├── pushing_description/   urdf/robot.urdf.xacro, launch/display.launch.py, rviz/
├── pushing_simulation/    worlds/arena.sdf, config/bridge.yaml, launch/sim.launch.py, rviz/, tools/generate_world.py
├── pushing_navigation/    config/slam_params.yaml, config/nav2_params.yaml, launch/slam.launch.py,
│                          launch/nav2.launch.py, maps/arena.{yaml,pgm}, tools/align_and_clean_map.py
├── pushing_mission/       pushing_mission/{cube_detector_node,mission_node,referee_node,arena,
│                          push_controller,color_detection}.py, launch/mission.launch.py,
│                          config/mission_params.yaml, test/
└── docs/                  robot_and_world.md, slam_and_navigation.md, perception_and_mission.md
```

## Bilinen sorunlar (WSL2)

| Belirti | Çözüm |
|---|---|
| Gazebo penceresi küçültülünce siyah ekranda takılıyor | Gazebo'yu küçültmeyin, arkada bırakın |
| RViz'de kamera (Image) paneli açılınca RViz donuyor | Kamerayı `ros2 run rqt_image_view rqt_image_view` ile izleyin; donan RViz'i `pkill -9 rviz2` ile kapatın |
| Simülasyon gerçek zamanın ~%40–50'si hızında akıyor | Sensörlerin WSL'de işlenmesinden kaynaklanıyor. Görev süresi simülasyon saatiyle ölçüldüğü için kuralları etkilemez |
| `git push` şifre kabul etmiyor | GitHub'dan "Personal access token (classic)" alıp şifre yerine girin |

## Kaynaklar

- ROS 2 Jazzy: https://docs.ros.org/en/jazzy/
- Gazebo Harmonic ve ROS 2 entegrasyonu: https://gazebosim.org/docs/harmonic/ros2_integration
- SLAM Toolbox: https://github.com/SteveMacenski/slam_toolbox
- Nav2: https://docs.nav2.org
