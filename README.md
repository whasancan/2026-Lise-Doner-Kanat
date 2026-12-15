# TÜBİTAK 2026 Liseler Arası İHA Yarışması — Döner Kanat Otonom Yazılımı

Bu depo, TÜBİTAK 2026 **Liseler Arası İHA Yarışması Döner Kanat Kategorisi** için hazırlanmış **ROS 2 Humble + Gazebo Harmonic + ArduPilot (`ArduCopter 4.5`)** otonom uçuş, görüntü işleme, görev durum makinesi, simülasyon ve yer kontrol istasyonu (YKİ) çalışma alanıdır.

Gerçek uçuş kontrol kartı hedefi **CubePilot Cube Orange+ (`CubeOrangePlus`)**, simülasyon hedefi **ArduCopter 4.5 SITL + Gazebo Sim 8 (Harmonic)** ortamıdır.

---

## İçindekiler

1. [Yarışma Kuralları ve Sistem Özeti](#1-yarışma-kuralları-ve-sistem-özeti)
2. [Sıfırdan Ubuntu 22.04 Kurulum Kılavuzu (AI ve Kurulumcu İçin)](#2-sıfırdan-ubuntu-2204-kurulum-kılavuzu-ai-ve-kurulumcu-için)
3. [Kurulum Sonrası Doğrulama Testleri](#3-kurulum-sonrası-doğrulama-testleri)
4. [Simülasyonu Çalıştırma](#4-simülasyonu-çalıştırma)
5. [Öğrenciler İçin Kod Haritası ve Geliştirme Rehberi](#5-öğrenciler-için-kod-haritası-ve-geliştirme-rehberi)
6. [Gerçek Donanıma (Cube Orange+) ve Test Sahasına Geçiş](#6-gerçek-donanıma-cube-orange-ve-test-sahasına-geçiş)
7. [Bilinen Tuzaklar ve Sorun Giderme](#7-bilinen-tuzaklar-ve-sorun-giderme)

---

## 1. Yarışma Kuralları ve Sistem Özeti

Şartname dosyası depo kökünde bulunur: `2026_İHA_Yarışmaları_Şartnamesi_TR_VBU_fNHq2.pdf` (V7). Kodun zorunlu kıldığı temel kurallar şunlardır:

* **Araç ve ağırlık:** Yalnızca döner kanat İHA. Yükler dahil toplam kalkış ağırlığı en fazla `4.0 kg`.
* **Fail-safe (Madde 9.2):** Radyo kaybında veya acil iptalde araç daima kontrollü **`LAND`** moduna geçer. **`RTL` modu yasaktır** ve yazılım katmanında (`FORBIDDEN_MODES`) engellenmiştir (`FS_THR_ENABLE 3`).
* **Kamera kısıtı (Madde 10.2.2):** Yalnızca yere dik bakan **tek bir (1) kamera** kullanılır.
* **Saha geometrisi:** `200 m x 300 m` uçuş alanı, aralarında `150 m` bulunan 2 referans direği (`Direk 1`, `Direk 2`), `30 m x 100 m` tarama alanı, üst irtifa limiti `120 m AGL`.
* **Görev 1 (maks. 5 dk, yüksüz):** Otonom kalkış, Direk 2 ve Direk 1'i dışarıdan alarak art arda 2 tur yatay 8 (`∞`) manevrası, Direk 2 arkasından dönüş, başlangıç/bitiş çizgisi geçişi ve otonom iniş.
* **Görev 2 (maks. 10 dk, 2 özdeş ağırlıklı yük):** Otonom kalkış, **Direk 2 dışından dönene kadar görüntü işleme kapalı**, ardından `30 m x 100 m` tarama alanında Sabit Kanat çeldirici dairelerini (`10 m` ve `2 m` çap) eleyerek 2 kare hedefi tespit etme, YKİ'de anlık etiketli kanıt gösterme, sıra bağımsız olarak ters renkli yükleri bırakma (hedef merkezinden en fazla `10 m` son durma mesafesi), bitiş çizgisi geçişi ve otonom iniş.
* **Ters renkli yük eşleşmesi (kodda sabitlenmiştir):**
	* **2 m x 2 m Mavi Kare Hedef** → **Kırmızı Yük** (`SLOT_RED_PAYLOAD = 0`, `SERVO9`, `/lise/payload_red/detach`)
	* **1 m x 1 m Kırmızı Kare Hedef** → **Mavi Yük** (`SLOT_BLUE_PAYLOAD = 1`, `SERVO10`, `/lise/payload_blue/detach`)

Mimari sözleşmenin tamamı `docs/ARCHITECTURE.md` dosyasındadır.

---

## 2. Sıfırdan Ubuntu 22.04 Kurulum Kılavuzu (AI ve Kurulumcu İçin)

Bu bölüm, yalnızca temiz **Ubuntu 22.04 LTS (Jammy, x86_64)** kurulu bir bilgisayara tüm altyapıyı tek seferde kuracak bir yapay zeka asistanı veya geliştirici için eksiksiz komut sırasıdır.

### Ön gereksinimler

* İşletim sistemi: **Ubuntu 22.04 LTS (Jammy)** (`lsb_release -cs` çıktısı `jammy` olmalıdır).
* Boş disk alanı: En az **10 GB** (ROS 2 + Gazebo Harmonic + ArduPilot derlemesi dahil).
* Grafik: Donanım OpenGL destekli GPU (NVIDIA veya Intel/AMD sürücüsü kurulu).

### Adım 1: Temel sistem ve Python paketlerini kur

`opencv-python` paketini `pip` ile sistem Python'una **kurmayın** (PyQt5 `xcb` eklentisiyle çakışır). OpenCV ve PyQt5 sistem `apt` paketlerinden kurulmalıdır.

```bash
sudo apt update && sudo apt install -y \
	git curl wget lsb-release gnupg ca-certificates software-properties-common \
	build-essential cmake make ninja-build ccache pkg-config \
	rapidjson-dev libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
	python3-pip python3-venv python3-dev \
	python3-opencv python3-numpy python3-yaml python3-pyqt5 python3-pytest

# Sistem Python'unda ROS 2 mavlink_bridge_node icin pymavlink
pip3 install --user pymavlink
```

### Adım 2: ROS 2 Humble kur

```bash
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
	-o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
	| sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update && sudo apt install -y \
	ros-humble-desktop \
	ros-humble-cv-bridge \
	ros-humble-image-transport \
	ros-humble-vision-msgs \
	python3-colcon-common-extensions \
	python3-rosdep
```

### Adım 3: Gazebo Sim 8 (Harmonic) ve ROS–Gazebo köprüsünü kur

```bash
sudo wget -q https://packages.osrfoundation.org/gazebo.gpg \
	-O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
	| sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

sudo apt update && sudo apt install -y gz-harmonic libgz-sim8-dev ros-humble-ros-gzharmonic
```

> **Alternatif (yalnızca `ros-humble-ros-gzharmonic` apt paketinin bulunmadığı durumlarda):**
> `ros_gz` paketini Harmonic için kaynak koddan `~/ros_gz_ws` içine derleyin (`scripts/env.sh` bu klasörü otomatik algılar):
> ```bash
> mkdir -p ~/ros_gz_ws/src && cd ~/ros_gz_ws/src
> git clone -b humble https://github.com/gazebosim/ros_gz.git
> cd ~/ros_gz_ws
> source /opt/ros/humble/setup.bash
> export GZ_VERSION=harmonic
> colcon build --packages-select ros_gz_interfaces ros_gz_bridge ros_gz_image
> ```

### Adım 4: Bu depoyu klonla

```bash
git clone https://github.com/whasancan/2026-Lise-Doner-Kanat.git ~/lise_ws
cd ~/lise_ws
```

*(Aşağıdaki komutlar depo kök dizininden, örneğin `~/lise_ws` içinden çalıştırılır.)*

### Adım 5: Proje içi izole `third_party` ortamını oluştur

`ArduPilot` derleme bağımlılıkları sistem Python'unu bozmaması için `third_party/.venv_ardupilot` içine izole kurulur. `COLCON_IGNORE` dosyası `colcon build` komutunun `third_party` klasörüne girmesini engeller.

```bash
mkdir -p third_party
touch third_party/COLCON_IGNORE

python3 -m venv third_party/.venv_ardupilot

# ONEMLI: setuptools<81 zorunludur (DroneCAN pydronecan pkg_resources gerektirir)
# ONEMLI: empy==3.3.4 zorunludur (empy 4.x ArduPilot waf ile uyumsuzdur)
third_party/.venv_ardupilot/bin/pip install --no-cache-dir \
	"setuptools<81" wheel empy==3.3.4 pexpect pymavlink MAVProxy \
	intelhex future lxml pyserial PyYAML

# Opsiyonel: MAVProxy'nin kullanilmayan vtk paketini kaldirarak ~600 MB disk kazan
third_party/.venv_ardupilot/bin/pip uninstall -y vtk || true
```

### Adım 6: `ardupilot_gazebo` eklentisini Gazebo Harmonic için derle

```bash
git clone --depth 1 https://github.com/ArduPilot/ardupilot_gazebo.git third_party/ardupilot_gazebo

export GZ_VERSION=harmonic
cmake -S third_party/ardupilot_gazebo \
	-B third_party/ardupilot_gazebo/build \
	-DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build third_party/ardupilot_gazebo/build -j$(nproc)

# Cikti dogrulamasi: libArduPilotPlugin.so olusmus olmali
ls -lh third_party/ardupilot_gazebo/build/libArduPilotPlugin.so
```

### Adım 7: `ArduPilot Copter-4.5` SITL derle

Yalnızca SITL için gerekli alt modüller indirilir (disk tasarrufu ve hızlı kurulum için `ChibiOS` vb. donanım modülleri hariç tutulur).

```bash
git clone --depth 1 --branch Copter-4.5 https://github.com/ArduPilot/ardupilot.git third_party/ardupilot

git -C third_party/ardupilot submodule update --init --depth 1 --recursive \
	modules/waf \
	modules/mavlink \
	modules/DroneCAN/DSDL \
	modules/DroneCAN/pydronecan \
	modules/DroneCAN/dronecan_dsdlc \
	modules/DroneCAN/libcanard

(
	export PATH="$PWD/third_party/.venv_ardupilot/bin:$PATH"
	cd third_party/ardupilot
	python ./waf configure --board sitl --no-submodule-update
	python ./waf copter -j$(nproc)
)

# Cikti dogrulamasi: arducopter SITL ikili dosyasi (~5 MB)
ls -lh third_party/ardupilot/build/sitl/bin/arducopter
```

### Adım 8: ROS 2 çalışma alanını derle

```bash
chmod +x scripts/*.sh scripts/*.py src/lise_sim/scripts/randomize_targets.py
source scripts/env.sh
colcon build --symlink-install
```

6 paketin tamamı (`lise_interfaces`, `lise_sim`, `lise_flight_bridge`, `lise_vision`, `lise_mission`, `lise_gcs`) hatasız derlenmelidir.

---

## 3. Kurulum Sonrası Doğrulama Testleri

Kurulumu yapan AI veya geliştirici, sistemin gerçekten çalıştığını aşağıdaki 4 komutun tamamında `exit code 0` görerek doğrulamalıdır.

### Test 1: Saf Python birim testleri (`21/21` geçmeli)

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
PYTHONPATH=$PWD/src/lise_flight_bridge:$PWD/src/lise_vision:$PWD/src/lise_mission \
python3 -m pytest -v \
	src/lise_flight_bridge/test \
	src/lise_vision/test \
	src/lise_mission/test
```

### Test 2: Canlı temel uçuş ve fiziksel yük bırakma duman testi (`~85 sn`)

```bash
source scripts/env.sh
bash -c '
set -euo pipefail
setsid bash scripts/start_sim.sh --headless > /tmp/lise_smoke_sim.log 2>&1 &
SIM_PGID=$!
trap "kill -TERM -$SIM_PGID 2>/dev/null || true; pkill -9 -f \"[g]z sim server|[a]rducopter\" 2>/dev/null || true" EXIT
sleep 6
ros2 run lise_flight_bridge mavlink_bridge_node --ros-args -p sim_mode:=true > /tmp/lise_smoke_bridge.log 2>&1 &
BRIDGE_PID=$!
trap "kill -TERM $BRIDGE_PID -$SIM_PGID 2>/dev/null || true; pkill -9 -f \"[g]z sim server|[a]rducopter\" 2>/dev/null || true" EXIT
sleep 3
python3 scripts/smoke_test_phase1.py
'
```

Beklenen çıktı: Kamera `1280x960` akışı, 6 m kalkış, kırmızı ve mavi yüklerin fiziksel olarak düşmesi, çift bırakma reddi ve `LAND` + disarm.

### Test 3: Canlı Görev 1 doğrulama uçuşu (`~4 dk`, 2 tur sonsuz)

```bash
source scripts/env.sh
bash -c '
set -euo pipefail
setsid bash scripts/start_sim.sh --headless > /tmp/lise_m1_sim.log 2>&1 &
SIM_PGID=$!
ros2 run lise_flight_bridge mavlink_bridge_node --ros-args -p sim_mode:=true > /tmp/lise_m1_bridge.log 2>&1 &
P1=$!
ros2 run lise_mission mission_fsm_node > /tmp/lise_m1_fsm.log 2>&1 &
P2=$!
trap "kill -TERM $P1 $P2 -$SIM_PGID 2>/dev/null || true; pkill -9 -f \"[g]z sim server|[a]rducopter\" 2>/dev/null || true" EXIT
sleep 10
python3 scripts/verify_missions_live.py --mission 1 --timeout 310
'
```

### Test 4: Canlı Görev 2 doğrulama uçuşu (`~3 dk`, görüntü işleme + 2 yük bırakma)

```bash
source scripts/env.sh
bash -c '
set -euo pipefail
setsid bash scripts/start_sim.sh --headless > /tmp/lise_m2_sim.log 2>&1 &
SIM_PGID=$!
ros2 run lise_flight_bridge mavlink_bridge_node --ros-args -p sim_mode:=true > /tmp/lise_m2_bridge.log 2>&1 &
P1=$!
ros2 run lise_vision vision_node > /tmp/lise_m2_vis.log 2>&1 &
P2=$!
ros2 run lise_mission mission_fsm_node > /tmp/lise_m2_fsm.log 2>&1 &
P3=$!
trap "kill -TERM $P1 $P2 $P3 -$SIM_PGID 2>/dev/null || true; pkill -9 -f \"[g]z sim server|[a]rducopter\" 2>/dev/null || true" EXIT
sleep 10
python3 scripts/verify_missions_live.py --mission 2 --timeout 360
'
```

Beklenen çıktı: Her iki yükün kendi hedef merkezine `< 1 m` hata ile (limit `10 m`) bırakılması, çeldirici dairelerin elenmesi ve `LAND` ile disarm.

---

## 4. Simülasyonu Çalıştırma

### Canlı görsel demo (Gazebo GUI + YKİ)

```bash
bash scripts/launch_live_demo.sh
```

1. Gazebo Sim ve **TEKNOFEST Liseler Arası Döner Kanat - YKİ** penceresi açılır. İki pencereyi yan yana yerleştirin.
2. İlk açılışta ArduCopter EKF3 ve GPS kilidi yaklaşık `30 sn` sürer. YKİ'de **`GPS/EKF: HAZIR`** (veya terminalde `[AP] EKF3 IMU0 is using GPS`) yazısını görünce düğmeye basın.
3. **Gorev 1 Baslat** veya **Gorev 2 Baslat** düğmesine tıklayın; araç `~1 sn` içinde arm olup kalkar.
4. Acil durumda **ACIL INIS (LAND - RTL YOK)** düğmesi aracı anında kontrollü inişe alır.
5. Görev 2 öncesinde 2x2 m mavi ve 1x1 m kırmızı kare hedeflerin yerini 30x100 m alan içinde rastgele değiştirmek için başka bir terminalde:
   ```bash
   source scripts/env.sh
   python3 src/lise_sim/scripts/randomize_targets.py
   ```
6. Kapatmak için terminalde `Ctrl+C` yapın veya YKİ penceresini kapatın.

---

## 5. Öğrenciler İçin Kod Haritası ve Geliştirme Rehberi

### Klasör yapısı

```text
.
├── README.md                           # Bu kurulum ve gelistirme kilavuzu
├── docs/ARCHITECTURE.md                # Paket sahipligi, ENU sozlesmesi, donanim gecisi
├── scripts/
│   ├── env.sh                          # Tum terminaller icin izole ROS 2 + Gazebo ortam betigi
│   ├── start_sim.sh                    # Gazebo Harmonic + ArduCopter SITL + ros_gz_bridge
│   ├── start_ardupilot_sitl.sh         # Yalnizca SITL (sim_vehicle.py) baslatici
│   ├── launch_live_demo.sh             # Tek komutla tam gorsel demo (Gazebo + ROS + YKI)
│   ├── smoke_test_phase1.py            # Temel kalkis / hareket / 2 yuk birakma / LAND testi
│   └── verify_missions_live.py         # Otomatik Gorev 1 ve Gorev 2 canli puan/dogrulama testi
└── src/
    ├── lise_interfaces/                # ROS 2 mesaj ve servis tanimlari (msg/, srv/)
    ├── lise_sim/                       # Malatya 200x300 m dunyasi, drone modeli, ArduCopter paramlari
    │   ├── worlds/malatya_field.sdf
    │   ├── models/iris_lise_drop/      # Tek asagi kamera + 2 fiziksel DetachableJoint yuku
    │   ├── models/payload_red/         # 0.15 kg kirmizi yuk (2x2 mavi kare icin)
    │   ├── models/payload_blue/        # 0.15 kg mavi yuk (1x1 kirmizi kare icin)
    │   ├── config/malatya_sim_field.yaml
    │   ├── config/lise_copter.parm     # Cube Orange+ & SITL ortak yarisma parametreleri
    │   └── config/sitl_overrides.parm  # Yalnizca SITL hizli acilis ayarlari
    ├── lise_flight_bridge/             # ArduCopter MAVLink (pymavlink) <-> ROS 2 koprusu
    │   └── lise_flight_bridge/
    │       ├── frames.py               # Saf ENU <-> NED koordinat ve yaw donusumleri
    │       ├── domain.py               # RTL yasagi, ters renk yuk haritasi, servo PWM tablosu
    │       ├── mavlink_client.py       # pymavlink baglantisi (GUIDED, LAND, DO_SET_SERVO)
    │       └── mavlink_bridge_node.py  # MultiThreaded ROS 2 dugumu (/flight/*)
    ├── lise_vision/                    # Tek asagi kamera ile kare hedef tespiti
    │   └── lise_vision/
    │       ├── square_detector.py      # HSV + 4 kose + dairesellik + metrik kenar boyutu filtresi
    │       ├── ground_projector.py     # Piksel (u,v) -> ENU (x,y) yer izdusumu (roll/pitch kompanzeli)
    │       ├── target_tracker.py       # Coklu kare dogrulama ve medyan konum kilitleme
    │       └── vision_node.py          # ROS 2 dugumu (/vision/annotated_image, /vision/target_map)
    ├── lise_mission/                   # Saha geometrisi, yorunge planlayicilar ve Gorev 1/2 FSM
    │   └── lise_mission/
    │       ├── field_geometry.py       # YAML yukleyici ve direk mesafesi hesabi
    │       ├── figure8_planner.py      # Gorev 1: 2 tur sonsuz (disaridan donus garantili)
    │       ├── lawnmower_planner.py    # Gorev 2: Direk 2 disi gecis + 30x100 m tarama + cikis
    │       ├── mission_fsm.py          # Saf durum makinesi (Gorev 1 + Gorev 2)
    │       └── mission_fsm_node.py     # ROS 2 dugumu (/mission/start, /mission/status)
    └── lise_gcs/                       # PyQt5 Yer Kontrol Istasyonu (hakem kanit ekrani)
        └── lise_gcs/
            ├── field_map_widget.py     # 2D canli pist haritasi
            └── gcs_node.py             # Kamera kanit kartlari, telemetri, butonlar, koordinat editoru
```

### Neyi değiştirmek istiyorsan hangi dosyaya bakmalısın?

| Yapmak istediğin değişiklik | Dosya | Açıklama |
| :--- | :--- | :--- |
| **Uçuş hızı, tırmanma/iniş hızı** | `src/lise_sim/config/lise_copter.parm` | `WPNAV_SPEED` (cm/s, varsayılan `1000` = 10 m/s), `LAND_SPEED` |
| **Direk koordinatları ve tarama alanı** | `src/lise_sim/config/malatya_sim_field.yaml` | `pole_1_enu`, `pole_2_enu`, `scan_zone_enu`, `finish_line_x_m` |
| **Görev 1/2 irtifası, direk mesafesi, bırakma toleransı** | `src/lise_mission/lise_mission/mission_fsm.py` (`MissionParams`) | `m1_cruise_alt_m`, `m2_scan_alt_m`, `m2_drop_alt_m`, `align_xy_tol_m` |
| **Mavi/Kırmızı HSV renk veya kare/daire eşikleri** | `src/lise_vision/lise_vision/square_detector.py` (`DetectorConfig`) | Gerçek güneş ışığına göre `blue_hsv_*`, `red_hsv_*`, `max_circularity` |
| **Gerçek kamera lens açısı / montaj ofseti** | `src/lise_vision/lise_vision/vision_node.py` ve `ground_projector.py` | `default_hfov_rad`, `camera_offset_body_flu` |
| **Yük bırakma servo kanalı ve PWM açıları** | `src/lise_flight_bridge/lise_flight_bridge/domain.py` (`SLOT_SPECS`) | Kırmızı yük = `SERVO9`, Mavi yük = `SERVO10`, `closed_pwm=1100`, `open_pwm=1900` |
| **Görev 1 sonsuz rotasının şekli** | `src/lise_mission/lise_mission/figure8_planner.py` | `pole_clearance_m` (varsayılan `14.0 m`), yay nokta sayısı |
| **YKİ arayüzü veya yeni buton/gösterge** | `src/lise_gcs/lise_gcs/gcs_node.py` | PyQt5 penceresi (`cv2` import edilmez, yalnızca `numpy`) |

### ROS 2 topic ve servis haritası

* **Yayınlanan topic'ler:**
	* `/flight/state` (`lise_interfaces/msg/VehicleState`) — 20 Hz araç konumu (ENU), hızı, modu, arm, batarya
	* `/flight/setpoint_cmd` (`lise_interfaces/msg/SetpointCommand`) — Görev FSM'den uçuş köprüsüne ENU hedef komutu
	* `/lise/camera/image_raw` ve `/lise/camera/camera_info` — Tek aşağı bakan kamera akışı
	* `/vision/detections` (`lise_interfaces/msg/TargetDetection`) — Kare bazlı tespitler
	* `/vision/target_map` (`lise_interfaces/msg/TargetMap`) — Kilitlenmiş Mavi 2x2 ve Kırmızı 1x1 ENU koordinatları
	* `/vision/annotated_image` (`sensor_msgs/msg/Image`) — Hakem kanıtı için etiketlenmiş canlı video
	* `/mission/status` (`lise_interfaces/msg/MissionStatus`) — Görev durumu, tur sayısı, süre, yük durumu
* **Servisler:**
	* `/mission/start` (`lise_interfaces/srv/StartMission`) — `mission_id: 1` veya `2`
	* `/mission/abort` ve `/flight/abort` (`lise_interfaces/srv/AbortMission`) — Daima kontrollü `LAND`
	* `/flight/arm_takeoff` (`lise_interfaces/srv/ArmTakeoff`) — `GUIDED` + arm + kalkış
	* `/flight/drop_payload` (`lise_interfaces/srv/DropPayload`) — `slot: 0` (Kırmızı yük) / `1` (Mavi yük)

### Geliştirme döngüsü (öğrenciler için)

1. Kodu düzenle (`--symlink-install` kullanıldığı için Python dosyalarını değiştirdikten sonra yeniden `colcon build` yapman gerekmez).
2. Yalnızca `lise_interfaces` (`.msg`/`.srv`) veya yeni dosya eklediysen tekrar derle:
   `source scripts/env.sh && colcon build --symlink-install`
3. Önce hızlı birim testlerini çalıştır (`0.2 sn` sürer):
   `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=$PWD/src/lise_flight_bridge:$PWD/src/lise_vision:$PWD/src/lise_mission python3 -m pytest -v src/lise_flight_bridge/test src/lise_vision/test src/lise_mission/test`
4. Ardından `bash scripts/launch_live_demo.sh` ile Gazebo'da canlı gör.

---

## 6. Gerçek Donanıma (Cube Orange+) ve Test Sahasına Geçiş

### Cube Orange+ ayarları

1. Mission Planner üzerinden mutlaka **`CubeOrangePlus`** (`ArduCopter 4.5`) yazılımını yükleyin (eski `CubeOrange` hedefi farklı işlemcidir, çalışmaz).
2. `src/lise_sim/config/lise_copter.parm` dosyasındaki parametreleri (`FS_THR_ENABLE 3` yani radyo kaybında `LAND`, `SERVO9/10`) karta uygulayın. **`sitl_overrides.parm` gerçek araca yüklenmez.**
3. Yardımcı bilgisayarda (Raspberry Pi / Jetson) köprüyü yalnızca 2 parametre değiştirerek başlatın:
   ```bash
   source scripts/env.sh
   ros2 run lise_flight_bridge mavlink_bridge_node --ros-args \
   	-p sim_mode:=false \
   	-p connection_url:=/dev/ttyACM0 \
   	-p baud:=921600
   ```
   *(UART kullanılıyorsa `/dev/ttyACM0` yerine `/dev/ttyTHS1` veya `/dev/ttyAMA0` yazın.)*
4. `vision_node`, `mission_fsm_node` ve `gcs_node` hiçbir kod değişikliği olmadan gerçek araçla çalışır. Gerçek USB/CSI kameranızın `/lise/camera/image_raw` ve `/lise/camera/camera_info` yayınladığından emin olun.

### Test sahası örtü ve yük hazırlığı

* **Mavi hedef örtüsü:** `2 m x 2 m`, **mat** (parlamayan) canlı mavi kumaş/keçe/mat branda.
* **Kırmızı hedef örtüsü:** `1 m x 1 m`, **mat** canlı kırmızı kumaş/keçe/mat branda.
* **Yükler (2 adet):** Renk hariç ağırlık ve boyutları özdeş, üzerinde yazı/QR/elektronik bulunmayan, yere düşünce parçalanmayan ve yuvarlanmayan **kırmızı ve mavi kum kesesi (beanbag)** veya yumuşak kaplı prizma. Kırmızı yük `SERVO9` yuvasına, mavi yük `SERVO10` yuvasına takılır.

---

## 7. Bilinen Tuzaklar ve Sorun Giderme

* **`No module named 'pkg_resources'` (ArduPilot derlerken):** `setuptools>=82` `pkg_resources` modülünü kaldırdı. `third_party/.venv_ardupilot/bin/pip install "setuptools<81"` çalıştırın.
* **`Could not load the Qt platform plugin "xcb"` (YKİ açılırken):** Sistem Python'unda `pip` ile kurulmuş `opencv-python` paketi PyQt5 ile çakışır. `gcs_node.py` içinde `cv2` kullanılmaz; yine de hata görürseniz `pip3 uninstall -y opencv-python` yapıp `sudo apt install python3-opencv` kullanın.
* **Gazebo açılınca ekran bembeyaz görünüyorsa:** Arka planda önceki çalıştırmadan kalan ikinci bir `gz sim server` çakışıyordur. `pkill -9 -f "[g]z sim|[a]rducopter"` çalıştırıp tekrar deneyin (`start_sim.sh` bunu otomatik yapar).
* **İlk kalkışta 20-35 sn bekleme:** ArduCopter açılışta EKF3 + GPS kilidi için ısınma bekler. YKİ'de `GPS/EKF: HAZIR` yazısı geldikten sonra başlatılan görevler `~1 sn` içinde kalkar.
* **`pytest` çalıştırırken `anyio` / `_pytest.scope` hatası:** Komutu daima `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` önekiyle çalıştırın.
* **`.venv_ardupilot` kesinlikle `~/.bashrc` veya `PATH`'e eklenmez:** Aksi halde `cv_bridge` sistem `numpy` sürümüyle çakışır. Her zaman yalnızca `source scripts/env.sh` kullanın.
