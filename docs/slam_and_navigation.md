# SLAM ve Navigasyon (Kişi 2)

Stack: **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**. Paket: `pushing_navigation`.

| Dosya | İçerik |
|---|---|
| `config/slam_params.yaml` | SLAM Toolbox (online async) ayarları |
| `launch/slam.launch.py` | Haritalama için SLAM Toolbox'ı başlatır |
| `maps/arena.yaml`, `maps/arena.pgm` | Kaydedilmiş, arena koordinatlarına hizalanmış ve temizlenmiş harita |
| `config/nav2_params.yaml` | Nav2 ayarları (Jazzy örnek dosyasından uyarlandı) |
| `launch/nav2.launch.py` | Harita + AMCL + Nav2 + Nav2 RViz ekranını başlatır |
| `tools/align_and_clean_map.py` | Yeni haritayı arena koordinatlarına hizalar ve gürültüyü temizler |

## 1. Haritalama (SLAM)

Üç terminal açın:

```bash
# Terminal 1: simülasyon (RViz ile)
ros2 launch pushing_simulation sim.launch.py
# Terminal 2: SLAM Toolbox
ros2 launch pushing_navigation slam.launch.py
# Terminal 3: klavyeyle sürüş (önce z'ye 5 kez basıp hızı düşürün)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

RViz'de **Add → By topic → /map → Map** ile haritayı ekleyin (Fixed Frame `odom` kalabilir).

Rota: sol bölümü dolaş → birinci ara duvarın ortasındaki geçitten orta bölüme → ikinci ara
duvarın aşağıdaki geçidinden sağ bölüme → aynı yoldan başlangıca dön (loop closure). Yavaş
dönün, küplere çarpmayın. Bütün duvarlar siyah çizgi olana kadar gezin.

Haritayı **simülasyonu kapatmadan** kaydedin, ardından hizalayıp temizleyin:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/cse412_ws/src/autonomous-object-pushing/pushing_navigation/maps/arena \
  --ros-args -p use_sim_time:=true
cd ~/cse412_ws/src/autonomous-object-pushing/pushing_navigation
python3 tools/align_and_clean_map.py
```

LiDAR 0.25 m'de, küpler 0.18 m yüksekliğinde olduğu için haritada **yalnızca duvarlar** görünür
(şartnamede beklenen davranış).

### Hizalama ve temizlik neden gerekli?

- SLAM'in `map` frame'i robotun doğduğu noktadan başlar. Betik `arena.yaml`'daki `origin`'i
  başlangıç konumu (-2.4, -1.4) kadar kaydırır; böylece **`map` koordinatları şartnamedeki arena
  koordinatlarıyla aynı olur** (kontrol: `origin` ≈ `[-3.0, -2.0, 0]`). Betik iki kez
  çalıştırılırsa tekrar kaydırmaz.
- İlk haritada sol bölümde kırmızı küpün yanında küçük bir gürültü izi çıktı. Nav2 bunu engel
  sanıp küpün arkasına gitmeyi engelliyordu. Betik sol bölümün iç kısmındaki (duvarlara 0.2 m'den
  uzak) siyah pikselleri siler. Orijinal harita `arena_backup.pgm` olarak saklanır (depoya
  gönderilmez).

## 2. Navigasyon (Nav2)

```bash
# Terminal 1: simülasyon (RViz'i Nav2 açacak)
ros2 launch pushing_simulation sim.launch.py rviz:=false
# Terminal 2: Nav2 (AMCL + planlayıcı + kontrolcü + RViz)
ros2 launch pushing_navigation nav2.launch.py
```

`Managed nodes are active` yazısını bekleyin. Robot başlangıç konumunu kendisi bilir
(`set_initial_pose`), RViz'de **2D Pose Estimate** vermeye gerek yoktur. Test için RViz'de
**Nav2 Goal** ile haritaya tıklayıp sürükleyerek hedef verin.

Test edildi: robot sol bölümden iki geçitten geçerek sağ bölüme kendi kendine gidiyor.

### Nav2 örnek ayarlarından yapılan değişiklikler

| Ayar | Değer | Neden |
|---|---|---|
| `base_frame_id` / `robot_base_frame` | `base_link` | Robotumuzda `base_footprint` yok |
| `footprint` (iki costmap) | `[[0.30, 0.18], [0.30, -0.18], [-0.21, -0.18], [-0.21, 0.18]]` | İtici dahil robot şekli (Kişi 1'in önerisi) |
| `inflation_radius` | 0.35 m (örnekte 0.70) | Dar geçitlerden geçebilmek için |
| `wz_max` (MPPI), velocity smoother açısal sınır | 1.5 rad/s | Şartnamedeki açısal hız sınırı |
| AMCL `set_initial_pose`, `initial_pose` | `true`, (-2.4, -1.4, yaw 0) | Başlangıç konumu |
| `use_composition` (launch) | `False` | Hata mesajları daha okunur |
| `xy_goal_tolerance`, `yaw_goal_tolerance` | 0.10 m, 0.15 rad (örnekte 0.25, 0.25; önce 0.05, 0.06) | Son hassas hizalamayı görevin ALIGN adımı yapıyor; sıkı tolerans MPPI'yi hedef etrafında saniyelerce oyalıyordu |
| `vx_max` (MPPI), velocity smoother doğrusal sınır | 0.65 m/s (önce 0.5) | Daha hızlı yol; şartname sınırı 0.8 m/s. Yerel costmap 4×4 m, `prune_distance` 2.0 |
| AMCL `update_min_d`, `update_min_a` | 0.05 m, 0.05 rad (örnekte 0.25, 0.2) | Son küçük dönüşlerde de LiDAR ile düzeltme yapsın |

### Hassas duruş testi

Hedef: yeşil küpün arkası, (-2.15, 0.0), yaw 0. Sonuç `SUCCEEDED`.

| | Hedef | AMCL tahmini | Gerçek (`gz model -m robot -p`) |
|---|---|---|---|
| x | -2.15 | -2.118 | -2.135 |
| y | 0.00 | -0.047 | -0.047 |
| yaw | 0° | -2.3° | -6.2° |

Konum ~5 cm içinde, yön hatası ~6° (AMCL güncelleme eşikleri küçültülmeden önce 11° idi).
Kalan yön hatasının kaynağı tekerleklerin dönüşte kayması. **Sonuç:** Nav2 robotu küpün
arkasına ~5 cm / ~6° hassasiyetle getirir; itmeden önceki son hizalama kamerayla (küpü
görüntünün ortasına alarak) yapılmalı.

## Ekibe arayüz bilgisi (Kişi 3 için)

- **Koordinatlar:** `map` frame'i = şartnamedeki arena frame'i. Küpler: kırmızı (-1.6, 1.2),
  yeşil (-1.6, 0.0), mavi (-1.6, -1.2). Hedefler: kırmızı (2.35, 1.2), yeşil (2.35, 0.0),
  mavi (2.35, -1.2).
- **Robotu bir noktaya göndermek:** `/navigate_to_pose` aksiyonu
  (`nav2_msgs/action/NavigateToPose`), `header.frame_id: map`. Python'da en kolay yol
  `nav2_simple_commander` paketindeki `BasicNavigator.goToPose()`.
- **Robotun konumu:** `/amcl_pose` (`geometry_msgs/PoseWithCovarianceStamped`) veya TF
  `map → base_link`.
- **Robot modeli:** gövdenin ağırlık merkezi 6 cm geri alındı; robot artık düz duruyor ve
  LiDAR küpleri görmüyor (önceden 3,8° öne eğikti).
- **İtme mesafesi:** Kişi 1'in belgesine göre itici küpe değdiğinde küp merkezi `base_link`'ten
  0.31 m öndedir.
- **Önemli:** Küpler LiDAR'da görünmediği için Nav2'nin costmap'lerinde de yoktur. Nav2 küplerin
  içinden geçen yollar planlayabilir; küpe giderken başka bir küpe çarpmamak için ara noktalar
  kullanın.

Komut satırından tek hedef denemek için:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -2.2, y: 0.0}, orientation: {w: 1.0}}}}"
```

## Bilinen sorunlar

- **WSL2'de Gazebo penceresi küçültülürse** siyah ekranda takılabilir ve simülasyon durabilir.
  Gazebo'yu küçültmeyin, arkada bırakın.
- `git push` şifre kabul etmez; GitHub'dan **Personal access token (classic, repo yetkili)** alıp
  şifre yerine onu girin.

## Kaynaklar

- SLAM Toolbox: https://github.com/SteveMacenski/slam_toolbox
- Nav2 dokümantasyonu: https://docs.nav2.org
- Nav2 Simple Commander: https://docs.nav2.org/commander_api/index.html
