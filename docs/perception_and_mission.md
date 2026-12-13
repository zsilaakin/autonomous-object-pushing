# Algılama ve görev (Kişi 3)

Stack: **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**. Paket: `pushing_mission`.

| Dosya | İçerik |
|---|---|
| `pushing_mission/color_detection.py` | HSV renk eşiği ile küp bulma, piksel → zemin izdüşümü (ROS'suz, test edilebilir) |
| `pushing_mission/cube_detector_node.py` | `cube_detector` düğümü: kamera görüntüsünden küplerin `map` konumları |
| `pushing_mission/arena.py` | Arena, duvarlar, küp/hedef konumları, **itme yolları**, Nav2 ara noktaları |
| `pushing_mission/push_controller.py` | İtme kontrolcüsü (yol takibi) ve hassas hizalama kontrolcüsü |
| `pushing_mission/mission_node.py` | `mission` düğümü: görev durum makinesi (Nav2 + kamera + itme) |
| `pushing_mission/referee_node.py` | `referee` düğümü: Gazebo gerçek konumlarından teslim/süre raporu (yalnızca test/video) |
| `launch/mission.launch.py` | Üç düğümü başlatır |
| `config/mission_params.yaml` | Hızlar, süreler, eşikler |
| `test/test_plan.py`, `test/test_detection.py` | Çevrimdışı testler (aşağıda) |

## Çalıştırma

```bash
cd ~/cse412_ws && colcon build --symlink-install && source install/setup.bash
# Terminal 1: simülasyon
ros2 launch pushing_simulation sim.launch.py rviz:=false
# Terminal 2: Nav2 (+ RViz). "Managed nodes are active" yazısını bekleyin
ros2 launch pushing_navigation nav2.launch.py
# Terminal 3: görev (süre burada başlar)
ros2 launch pushing_mission mission.launch.py
```

Görevi **robot başlangıç noktasındayken** başlatın: `mission` düğümü AMCL'e başlangıç
konumunu (-2.4, -1.4, yaw 0) tekrar gönderir (`set_initial_pose: true`).

İzlemek için:

```bash
ros2 topic echo /mission/state      # durum makinesi adımları
ros2 topic echo /referee/report     # teslim edilen küpler ve süre
ros2 run rqt_image_view rqt_image_view /cube_detector/image   # algılama kutuları
```

RViz'e (Nav2 ekranı) eklenebilecekler: **Path** `/mission/push_path` (küpün izleyeceği yol),
**MarkerArray** `/cubes/markers` (kameranın bulduğu küpler).

## 1. Kamera ile küp algılama (`cube_detector`)

| Konu | Tip | Yön |
|---|---|---|
| `/camera/image_raw`, `/camera/camera_info` | `sensor_msgs/Image`, `CameraInfo` | giriş |
| `/cubes/red`, `/cubes/green`, `/cubes/blue` | `geometry_msgs/PointStamped` (`map`) | çıkış |
| `/cubes/markers` | `visualization_msgs/MarkerArray` | RViz |
| `/cube_detector/image` | `sensor_msgs/Image` | hata ayıklama görüntüsü |

1. **Renk:** Görüntü HSV'ye çevrilir. Küpler çok doygun (S ≈ 240), hedef bölgeler soluk
   (S ≈ 80–100), zemin ve duvarlar gri (S ≈ 0). Bu yüzden `S ≥ 130` eşiği yalnızca küpleri
   bırakır; renk tonu (H) kırmızı (0–10 ve 170–180), yeşil (40–85), mavi (100–135) ayırır.
   Küçük gürültü açma (morphological opening) ile silinir, her renk için en büyük bölge alınır.
2. **Konum:** Bölgenin alt sınırı küpün yere değdiği kenarlardır. Bu pikseller kamera
   iç parametreleri (`K`) ve TF `map → camera_optical_link` ile ışın olarak `map`'e çevrilip
   zemin düzlemiyle (`z = -0.05`, base_link aks yüksekliğinde) kesiştirilir. Küpler başlangıçta
   eksenlere hizalı olduğundan, görünen en yakın kenarın yarım küp (0.09 m) arkası merkezdir.
3. Görüntü kenarına değen bölgeler (ör. iticinin içindeki küp) konumlandırılmaz, çünkü yere
   değdiği kenar görünmez.

Sentetik görüntülerde (URDF'teki kamera geometrisiyle çizilen) hata < 3 cm.

## 2. Görev durum makinesi (`mission`)

Sıra (başlangıç yuvaları): **alt → orta → üst** (varsayılan dizilimde mavi → yeşil → kırmızı).
Alt yuva robotun başlangıç pozunun hemen önünde olduğu için ilk o itilir, Nav2 yolu gerekmez.
Testler her sıranın ve her renk diziliminin itme yollarını çarpışmasız doğrular. Her küp için:

```
NAVIGATE ──► ALIGN ──► DETECT ──► PUSH ──► BACK_OFF ──► (sonraki küp) ... ──► DONE
                ▲         │
                └─────────┘  küp plandan > 4 cm farklıysa yol yeniden hesaplanır (bir kez)
```

| Durum | Ne yapar |
|---|---|
| `NAVIGATE` | Nav2 `NavigateThroughPoses` (BasicNavigator): ara noktalar + **gözlem pozu** (küpün 0.80 m arkası, ilk itme yönüne bakar). Başarısız olursa bir kez `goToPose` |
| `ALIGN` | Nav2 hedef toleransı 0.10 m / 0.15 rad olduğu için kendi dön-sür-dön kontrolcüsüyle gözlem pozuna ±2 cm / ±2° hizalanır |
| `DETECT` | 0.8 s boyunca tüm `/cubes/<renk>` ölçümleri toplanır. Yuvanın 0.40 m yakınında en çok görülen renk küpün rengidir ve **hedef bölgeyi bu renk belirler**; medyan ölçüm küp konumu olur. Hiç görülmezse robot ±20° dönüp tekrar bakar, yine yoksa varsayılan plana döner |
| `PUSH` | Yavaşça (0.12 m/s) küpe yaklaşır, değince düz kısımlarda 0.28 m/s, virajlarda ve hedefe son 0.30 m'de 0.20 m/s ile iter. Küp, iki duvar geçidinden geçen yolu izleyerek hedefin ortasına götürülür |
| `BACK_OFF` | 0.35 m geri gelir (0.25 m/s), küp hedefte kalır |

Durumlar `/mission/state` konusunda yayınlanır. 8 dakikalık sınır (`mission_time_limit`)
aşılırsa görev durur.

### İtme kontrolcüsü

İtici küpe değdiğinde küp merkezi `base_link`'in 0.31 m önündedir. Bu noktaya **P** diyelim.
Diferansiyel sürüşte P'nin hızı `Ṗ = v·h + 0.31·ω·n` (h: yön, n: sol normal). İstenen P hızı
`u` için `v = u·h`, `ω = (u·n)/0.31` seçilir (geri besleme doğrusallaştırma). P, yol üzerinde
0.30 m ileriye bakan bir hedefe doğru sürülür (pure pursuit). Robot gövdesi P'yi bir römork
gibi izler, böylece küp U şeklindeki iticinin içinde kalır. İterken `v ≥ 0.02` (küpten
geri çekilmez) ve `|ω| ≤ 0.8 rad/s`.

Nav2 küpleri göremediği için (LiDAR'ın altında kalırlar) itme Nav2 ile değil bu kontrolcüyle
yapılır; Nav2 yalnızca küpe yaklaşmak için kullanılır (şartname: "use Nav2 to reach a pre-push
pose").

### İtme yolları (küp merkezinin izlediği yol, `arena.py`)

Duvar geçitleri: x = -0.35'te y ∈ [-0.55, 0.55], x = 0.90'da y ∈ [-1.00, 0.20]. Robot 0.36 m
geniş olduğu için iki geçit de neredeyse yatay geçilir: önce y = 0'da birinci geçit, sonra
y = -0.35'te ikinci geçit.

| Küp | Yol |
|---|---|
| Yeşil | (-1.6, 0) → (-0.2, 0) → (0.4, -0.35) → (1.3, -0.35) → (1.8, -0.05) → **(2.35, 0)** |
| Kırmızı | (-1.6, 1.2) → … sol bölümde aşağı kıvrılır → (-0.2, 0) → (0.4, -0.35) → (1.3, -0.35) → (1.85, 0.3) → **(2.35, 1.2)** |
| Mavi | (-1.6, -1.2) → … sol bölümde yukarı kıvrılır → (-0.2, 0) → (0.4, -0.35) → (1.3, -0.4) → (1.85, -0.85) → **(2.35, -1.2)** |

Nav2 ara noktaları (`NAV_VIAS`), gidiş yolunun bekleyen ve teslim edilmiş küplere değmemesi
için seçildi.

## 3. Testler

ROS olmadan çalışır (`numpy`, `opencv-python`, `pytest` yeterli):

```bash
cd pushing_mission && python3 -m pytest test/test_plan.py test/test_detection.py
```

- `test_plan.py`: Görevin tamamını ideal kinematikle simüle eder (küp iticide). Her adımda
  robot ayak izi ve küp duvarlardan ≥ 4 cm, diğer küplerden ≥ 5 cm uzakta mı; her küp
  hedef merkezine < 5 cm mi bitiyor; Nav2 ara nokta bacakları küplerden uzak mı. Simülasyonda
  duvarlara en yakın mesafe 0.21 m, itme süreleri yeşil 34 s, kırmızı 43 s, mavi 39 s.
- `test_detection.py`: URDF kamera geometrisiyle sentetik görüntü çizer (zemin, soluk hedef
  bölgeler, küpler), algılayıcının her küpü bulup konumunu < 3–4 cm hatayla verdiğini ve
  soluk hedef bölgeleri küp sanmadığını kontrol eder.

`colcon test --packages-select pushing_mission` ayrıca flake8/pep257 kontrollerini çalıştırır.

## Bilinen sınırlar / ayar önerileri

- Testler ideal fizik varsayar. Gazebo'da küp itici içinde kayabilir; kayarsa önce
  `push_speed` (önce 0.15'e, gerekirse 0.10'a) ve `max_push_angular` (ör. 0.5) düşürülmeli.
- Nav2 küpleri görmediği için yol planı küplerin içinden geçebilir; ara noktalar bunu
  önlemek için. Gazebo'da robot bir küpe değerse `NAV_VIAS` düzenlenmeli.
- Küp konumu yalnızca gözlem pozunda ölçülür; itme sırasında küp kaybedilirse tekrar
  denenmez.
- `referee` düğümü `/world_poses` (Gazebo gerçek konumları) kullanır; görev mantığı bu
  bilgiyi **kullanmaz**.
