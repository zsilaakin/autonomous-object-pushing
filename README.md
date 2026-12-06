# autonomous-object-pushing — CSE412 / BYM412 Autonomous Object-Pushing Challenge

Gazebo'da diferansiyel sürüşlü bir robot, sabit yarışma arenası, SLAM Toolbox ile haritalama,
Nav2 ile kayıtlı haritada navigasyon, kamera ile küp algılama ve üç küpü renk hedeflerine
otonom iten görev düğümü.

| Paket | Sorumlu | İçerik |
|---|---|---|
| `pushing_description` | Kişi 1 | Robot modeli (URDF/Xacro), Gazebo eklentileri, sensörler, itici |
| `pushing_simulation` | Kişi 1 | Arena dünyası (SDF), robotu doğurma, ros_gz_bridge |
| `pushing_navigation` | Kişi 2 | SLAM Toolbox, kayıtlı harita, AMCL, Nav2 |
| `pushing_mission` | Kişi 3 | Küp algılama, görev durum makinesi, hakem |

Robot ve dünya ayrıntıları, konu listesi ve ölçü tablosu: [docs/robot_and_world.md](docs/robot_and_world.md)

## Yazılım sürümleri

| Bileşen | Sürüm |
|---|---|
| İşletim sistemi | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy Jalisco |
| Simülatör | Gazebo Harmonic (gz-sim 8, `ros-jazzy-ros-gz` ile gelir) |
| SLAM | slam_toolbox (Jazzy paketi) |
| Navigasyon | Nav2 (Jazzy paketi) |

> Raporu yazmadan önce tam sürümleri şu komutla alın ve bu tabloyu güncelleyin:
> `dpkg -l | grep -E "ros-jazzy-(slam-toolbox|navigation2|ros-gz) " ; gz sim --version`

## 1. Kurulum (Ubuntu 24.04)

```bash
# ROS 2 Jazzy deposu
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade -y

# ROS 2 + proje bağımlılıkları
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-cv-bridge ros-jazzy-tf2-tools \
  python3-opencv python3-numpy python3-yaml \
  python3-colcon-common-extensions python3-rosdep
sudo rosdep init; rosdep update
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 2. Derleme

```bash
mkdir -p ~/cse412_ws/src && cd ~/cse412_ws/src
git clone https://github.com/zsilaakin/autonomous-object-pushing.git
cd ~/cse412_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
echo "source ~/cse412_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 3. Haritalama (zamanlayıcı başlamadan önce, teleop serbest)

Her komut ayrı bir terminalde:

```bash
# T1: Gazebo + robot + köprü
ros2 launch pushing_simulation sim.launch.py rviz:=false
# T2: SLAM Toolbox + RViz
ros2 launch pushing_navigation slam.launch.py
# T3: Klavye ile sürüş (i: ileri, j/l: dön, k: dur, , : geri; hızı düşük tutun)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Arenanın her köşesini dolaşın. **Robotu küplere çarptırmayın** (LiDAR küpleri görmez, iterseniz
başlangıç yerleri bozulur; bozulursa simülasyonu yeniden başlatın).
RViz'de Fixed Frame `map` olmalı, harita oluştukça görünür.

Haritayı kaydedin ve harita çerçevesini arena çerçevesine taşıyın:

```bash
MAPS=~/cse412_ws/src/autonomous-object-pushing/pushing_navigation/maps
ros2 run nav2_map_server map_saver_cli -f $MAPS/arena
ros2 run pushing_navigation fix_map_origin.py $MAPS/arena.yaml
cd ~/cse412_ws && colcon build --symlink-install   # yeni harita dosyaları kurulsun
```

Kaydedilen `arena.yaml` ve `arena.pgm` dosyalarını GitHub'a da yükleyin (`pushing_navigation/maps/`).

`fix_map_origin` neden gerekli: SLAM Toolbox harita çerçevesini robotun başladığı noktaya
(-2.4, -1.4) koyar. Bu komut harita orijinini kaydırarak harita koordinatlarını şartnamedeki arena
koordinatlarıyla (orijin arena merkezi) aynı yapar. Bir haritaya yalnızca bir kez uygulanır.

## 4. Resmi görev (8 dakika)

Tüm terminalleri kapatıp simülasyonu yeniden başlatın (küpler başlangıç yerinde olsun):

```bash
# T1
ros2 launch pushing_simulation sim.launch.py rviz:=false
# T2: kayıtlı harita + AMCL (başlangıç pozu otomatik verilir) + Nav2 + RViz
ros2 launch pushing_navigation nav.launch.py
```

RViz'de robotun haritaya oturduğunu (LiDAR noktaları duvarların üstünde) kontrol edin.
Gerekirse RViz'deki "2D Pose Estimate" ile düzeltin. **Bu, zamanlayıcıdan önceki hazırlıktır.**

```bash
# T3: ZAMANLAYICI BURADA BAŞLAR - bundan sonra hiçbir elle müdahale yok
ros2 launch pushing_mission mission.launch.py
```

Terminalde `mission` durum değişikliklerini ve `[REFEREE]` satırlarını görürsünüz:
`[REFEREE] GREEN cube DELIVERED at t = 74.2 s` gibi.

## 5. Sistem mimarisi

```
Gazebo Harmonic (arena.sdf + robot)
  ├─ DiffDrive ── /odom, /tf (odom→base_link)  ◄── /cmd_vel
  ├─ gpu_lidar ── /scan (düzlem 0.25 m)
  ├─ camera ───── /camera/image_raw, /camera/camera_info
  └─ JointStatePublisher ── /joint_states → robot_state_publisher → /tf_static, /tf
            │  (ros_gz_bridge, pushing_simulation/config/bridge.yaml)
            ▼
SLAM Toolbox (haritalama) ── /map, map→odom   ──►  map_saver_cli → pushing_navigation/maps/arena.{yaml,pgm}

map_server + AMCL ── /map, map→odom
planner_server (NavFn) + controller_server (Regulated Pure Pursuit)
behavior_server + bt_navigator ── NavigateToPose action
            ▲
cube_detector ── /cube_detections (JSON, map çerçevesi), /cube_markers, debug görüntü
            ▼
mission (durum makinesi) ── NavigateToPose (uzun yollar) + /cmd_vel (yaklaşma ve itme)
referee (yalnızca gözlemci) ── Gazebo gerçek pozlarıyla teslimleri raporlar
```

TF ağacı: `map → odom → base_link → {chassis_link, left/right_wheel_link, caster_link,
pusher_link, lidar_link, camera_link → camera_optical_link}`

### Görev mantığı (pushing_mission/pushing_mission/mission.py)

1. **WAIT_READY**: AMCL'den `map→base_link` ve Nav2 eylem sunucusu beklenir.
2. **SCAN**: Başlangıçta robot yerinde 0 → 1.35 rad döner, kamera üç küpü bulur ve konumları
   nominal başlangıç konumlarıyla eşleştirilir (eşleşmezse nominal konum kullanılır).
3. Her küp için (sıra: yeşil, mavi, kırmızı):
   - **TRAVEL**: `<renk>_route` ara noktalarına Nav2 `NavigateToPose` ile gidilir.
   - **APPROACH**: Segment başının 0.50 m gerisindeki itme öncesi poza düz gidilir, yön hizalanır.
   - **REFINE**: İlk segmentte kamera küpü tekrar ölçer, gerekirse poz düzeltilir.
   - **PUSH**: Düşük hızda (0.18 m/s) çizgi takibiyle itilir (Stanley tipi yön + çapraz hata kontrolü).
   - **BACKOFF**: 0.25 m geri çekilir.

Neden itme için Nav2 yerine kendi kontrolcümüz? Küpler (0.18 m) LiDAR düzleminin (0.25 m)
altında kalır; Nav2 costmap'leri küpleri görmez. Bu yüzden Nav2 duvarlar arasındaki uzun
yolculuklarda, kendi poz kontrolcümüz ise kısa yaklaşma ve kontrollü itmede kullanılır.

İtme yolları duvar boşluklarından geçecek şekilde seçildi: x = -0.35'te boşluk y ∈ (-0.55, 0.55),
x = 0.90'da y ∈ (-1.00, 0.20). Küp ve arkasındaki robot için güvenli koridor yaklaşık
y ∈ [-0.32, -0.03]. Yollar `pushing_mission/config/mission_plan.yaml` içinde; değiştirdikten sonra
`python3 pushing_mission/tools/check_plan.py` ile duvar/küp mesafelerini kontrol edin (`pip install shapely`).

## 6. Paket yapısı

```
autonomous-object-pushing/
├── pushing_description/     # Kişi 1
│   ├── urdf/robot.urdf.xacro          # robot (şartname ölçüleri)
│   ├── launch/display.launch.py       # Gazebo'suz model kontrolü
│   └── rviz/display.rviz
├── pushing_simulation/      # Kişi 1
│   ├── worlds/arena.sdf               # arena (tools/generate_world.py ile üretilir)
│   ├── config/bridge.yaml             # ros_gz_bridge konuları
│   ├── launch/sim.launch.py           # Gazebo + robot + köprü
│   ├── rviz/sim.rviz
│   └── tools/generate_world.py
├── pushing_navigation/      # Kişi 2
│   ├── config/slam_toolbox.yaml, nav2_params.yaml
│   ├── launch/slam.launch.py, nav.launch.py
│   ├── maps/                          # kaydedilen harita buraya
│   ├── rviz/navigation.rviz
│   └── scripts/fix_map_origin.py      # SLAM haritasını arena çerçevesine taşır
├── pushing_mission/         # Kişi 3
│   ├── pushing_mission/cube_detector.py   # HSV renk algılama + piksel→harita izdüşümü
│   ├── pushing_mission/mission.py         # durum makinesi, Nav2 istemcisi, itme kontrolcüsü
│   ├── pushing_mission/referee.py         # teslim hakemi (Gazebo gerçek pozları)
│   ├── config/mission_plan.yaml, perception.yaml
│   ├── launch/mission.launch.py
│   └── tools/check_plan.py            # itme yollarının çevrimdışı geometri kontrolü
└── docs/robot_and_world.md
```

## 7. Ayar ve sorun giderme

| Belirti | Ne yapmalı |
|---|---|
| Gazebo açılmıyor / siyah ekran | `gz sim shapes.sdf` ile deneyin. Ekran kartı sürücüsünü güncelleyin. Son çare: `export LIBGL_ALWAYS_SOFTWARE=1` |
| `/scan` veya kamera boş | `gz topic -l` ile Gazebo konularına bakın, `ros2 topic hz /scan` |
| RViz'de robot modeli yok | Fixed Frame'i önce `odom` yapın; `ros2 run tf2_tools view_frames` |
| AMCL oturmuyor | RViz "2D Pose Estimate" ile başlangıç pozunu verin; haritada `fix_map_origin` çalıştı mı? |
| Küp algılanmıyor | `/cube_detector/debug_image` görüntüsüne bakın; `pushing_mission/config/perception.yaml` HSV aralıklarını ayarlayın |
| Küp itiş sırasında kayıyor | `push_speed` düşürün (0.12), `crosstrack_gain` / `heading_gain` ayarlayın |
| Küp hedefte tam içeride değil | `pushing_mission/config/mission_plan.yaml` içindeki son nokta (ör. `2.30`) değerini 0.05 m oynatın |
| Robot dönerken duvara/küpe sürtüyor | `pre_push_dist` veya ilgili `_route` noktalarını değiştirin, `check_plan.py` çalıştırın |

`mission_plan.yaml` dizilerinde tüm sayıları ondalıklı yazın (`2` değil `2.0`); ROS parametre
tipi karışırsa düğüm başlamaz.

## 8. Kurallar ile uyum

- Haritalama ve yerelleştirme zamanlayıcıdan önce yapılır (teleop yalnızca haritalamada).
- `mission.launch.py` başladıktan sonra hiçbir komut, poz veya yazılım değişikliği yapılmaz.
- Robot: iki tahrikli teker + bir pasif sarhoş teker, 0.40×0.30×0.20 m gövde, 0.10 m teker çapı,
  0.30 m teker arası; 2D LiDAR (0.25 m), ön RGB kamera, odometri; sabit pasif U itici.
- Hız sınırları DiffDrive eklentisinde 0.8 m/s ve 1.5 rad/s olarak uygulanır.
- `referee` düğümü yalnızca rapor ve video kanıtı içindir; görev mantığı onu kullanmaz.

## Kaynaklar

- ROS 2 Jazzy belgeleri: https://docs.ros.org/en/jazzy/
- Gazebo Harmonic ve ros_gz: https://gazebosim.org/docs/harmonic/ros2_integration
- SLAM Toolbox: https://github.com/SteveMacenski/slam_toolbox
- Nav2: https://docs.nav2.org/
- OpenCV: https://docs.opencv.org/
