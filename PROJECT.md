# Aerial Interceptor — Proje Dökümanı

> **Amaç:** PX4 + Gazebo + ROS 2 Humble tabanlı simülasyon ortamında, sabit kanatlı bir İHA (kameralı Cessna modeli — "Avcı") kullanarak hava sahasındaki hedef İHA'yı ("Av") tespit etmek ve takip etmek.

---

## 1. Proje Özeti

Bu proje, bir **sabit kanatlı İHA** (fixed-wing UAV) için otonom hava-hava gözetleme ve önleme (interception) sistemi geliştirmeyi hedefler.

**Senaryo:** Simülasyonda 2+ İHA uçar:

- **Avcı İHA** (`rc_cessna_cam`): Burun kameralı Cessna modeli. Bu projede yazılan yazılım tarafından kontrol edilir. (PX4 Instance 1)
- **Av İHA(lar)** (`rc_cessna`): `hunt_controller` tarafından otonom uçurulan hedef İHA'lar. Farklı uçuş desenleri ile hareket ederler (orbit, waypoint, random). (PX4 Instance 2+)

Sistem üç bağımsız modülden (ayrı ROS 2 paketleri) oluşur:

| Modül       | Paket Adı             | Dil    | Sorumluluk                                                                     |
| ----------- | --------------------- | ------ | ------------------------------------------------------------------------------ |
| **Görüntü** | `interceptor_vision`  | C++    | Kamera görüntüsünü işleyerek hedef İHA tespiti (YOLO/ONNX) ve koordinat çıkışı |
| **Kontrol** | `interceptor_control` | Python | Offboard modda uçuş kontrolü: devriye (orbit) ve takip (pursuit/PID)           |
| **Av**      | `hunt_controller`     | Python | Av İHA'ları otonom uçurma: orbit, waypoint, random uçuş desenleri              |

---

## 2. Teknoloji Yığını

| Bileşen                | Teknoloji / Araç                 | Rol                                           |
| ---------------------- | -------------------------------- | --------------------------------------------- |
| Uçuş Kontrolcüsü       | **PX4 Autopilot (SITL)**         | Sabit kanatlı İHA'nın uçuş kontrol yazılımı   |
| Simülasyon             | **Gazebo (gz-sim / Gazebo Sim)** | 3D fizik simülasyonu, kamera sensörü          |
| Middleware             | **ROS 2 Humble**                 | Node'lar arası iletişim, topic'ler, servisler |
| Uçuş-ROS Köprüsü       | **XRCE-DDS (Micro XRCE-DDS)**    | PX4 ↔ ROS 2 iletişimi (`px4_msgs`)            |
| Simülasyon-ROS Köprüsü | **ros_gz_bridge**                | Gazebo sensör verileri → ROS 2 topic'leri     |
| Görüntü İşleme         | **OpenCV + cv_bridge**           | Kamera frame okuma, dönüştürme, çizim         |
| Nesne Tespiti          | **ONNX Runtime (C++)**           | YOLO ONNX modeli ile hedef İHA tespiti        |
| Programlama Dili       | **C++17 (tamamı)**               | Tüm ROS 2 node'ları                           |
| Build Sistemi          | **colcon / ament_cmake**         | ROS 2 paket derleme                           |

---

## 3. Mimari Genel Bakış

```
┌───────────────────────────────────────────────────────────────┐
│                       GAZEBO SİMÜLASYON                       │
│  ┌──────────────┐     ┌──────────────────────────────┐       │
│  │  AVCI İHA    │     │  AV İHA                       │       │
│  │  rc_cessna_  │     │  (harici kontrol)             │       │
│  │  cam + kamera│     └──────────────────────────────┘       │
│  └──────┬───────┘                                             │
│         │ kamera görüntüsü (gz topic)                         │
└─────────┼─────────────────────────────────────────────────────┘
          │ ros_gz_bridge
          ▼
┌─────────────────────── ROS 2 HUMBLE ───────────────────────────┐
│                                                                 │
│  ┌──────────────────────────┐  ┌───────────────────────────┐   │
│  │  interceptor_vision      │  │  interceptor_control      │   │
│  │  (Görüntü Paketi)        │  │  (Kontrol Paketi)         │   │
│  │                          │  │                           │   │
│  │  • Kamera sub            │  │  • Hedef koordinat sub    │   │
│  │  • ONNX YOLO inference   │──▶  • Offboard mod yönetimi  │   │
│  │  • Hedef konum pub       │  │  • Devriye modu (orbit)   │   │
│  │  • OpenCV görüntü ekranı │  │  • Takip modu (PID)       │   │
│  └──────────────────────────┘  │  • Velocity setpoint      │   │
│                                └────────────┬──────────────┘   │
│                                             │ px4_msgs          │
└─────────────────────────────────────────────┼──────────────────┘
                                              │ XRCE-DDS
                                              ▼
                                     ┌──────────────────┐
                                     │  PX4 SITL        │
                                     │  (Offboard Mode) │
                                     └──────────────────┘
```

---

## 4. Modüller — Detaylı Açıklama

### 4.1 Görüntü Modülü — `interceptor_vision`

**Giriş:**

- `sensor_msgs/msg/Image` — Gazebo kamerasından `ros_gz_bridge` üzerinden gelen ham görüntü

**Çıkış:**

- Hedef tespit bilgisi (bounding box, merkez koordinat, confidence)
- Ekranda canlı görüntü penceresi (OpenCV `imshow`)

**İşleyiş:**

1. Kamera topic'ine abone ol
2. `cv_bridge` ile `sensor_msgs::msg::Image` → `cv::Mat` dönüşümü
3. ONNX Runtime ile YOLO modeline frame besle (C++ inference)
4. Hedef İHA tespit edildiyse:
   - Bounding box'ı görüntü üzerine çiz
   - Hedef merkezinin piksel koordinatlarını (u, v) hesapla
   - Koordinatları ROS 2 topic'ine yayınla
5. Tespit yoksa boş/sıfır mesaj yayınla
6. İşlenmiş görüntüyü ekrana bas

**YOLO Model Durumu:** `TODO` — Eğitilmiş model dosyası (`.onnx`) henüz mevcut değil.

### 4.2 Kontrol Modülü — `interceptor_control`

**Giriş:**

- Görüntü modülünden hedef koordinatları (piksel bazlı)
- PX4'ten İHA durum bilgileri (`px4_msgs`)

**Çıkış:**

- PX4'e offboard komutları: `TrajectorySetpoint` (velocity control), `OffboardControlMode`

**Kontrol Arayüzü:** `TrajectorySetpoint` — **Velocity Control** modu

- Sabit kanatlı İHA için en güvenli ve kararlı yöntem
- Stall (perdövites) riskini minimize eder
- Gaz yönetimi PX4 tarafından otomatik yapılır

**İşleyiş:**

1. PX4 ile XRCE-DDS üzerinden iletişim kur
2. Offboard modu aktif et ve arm et
3. **Hedef yok → Devriye Modu:**
   - Daire çizerek uçuş (velocity vektörü ile orbit pattern)
   - Belirli bir merkez ve yarıçap etrafında sabit yükseklikte dönme
4. **Hedef var → Takip Modu:**
   - Hedef İHA'nın görüntüdeki piksel koordinatlarını al
   - PID kontrolcüsü ile hedefi görüntü merkezinde tutacak velocity komutu üret
   - İHA'yı hedefe doğru yönlendir ve yakınlaştır

---

## 5. Dosya Yapısı

```
uav_project_ws/
├── PROJECT.md                                # Bu dosya
├── launch_sim.sh                             # Tek İHA simülasyon script'i
├── launch_multi_sim.sh                       # Multi-İHA simülasyon script'i
├── .agents/context.md                        # AI asistan bağlam dosyası
└── src/
    ├── interceptor_vision/                   # Görüntü işleme ROS 2 paketi (C++)
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── include/interceptor_vision/
    │   │   └── vision_node.hpp
    │   ├── src/
    │   │   └── vision_node.cpp
    │   ├── config/
    │   │   └── vision_params.yaml
    │   └── models/                           # YOLO ONNX model dosyaları
    │       └── best.onnx                     # TODO: Eğitilmiş model
    │
    ├── interceptor_control/                  # Uçuş kontrol ROS 2 paketi (C++) *(OLD)
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── include/interceptor_control/
    │   │   └── control_node.hpp
    │   ├── src/
    │   │   └── control_node.cpp
    │   ├── config/
    │   │   └── control_params.yaml
    │   └── launch/
    │       └── interceptor.launch.py
    │
    ├── hunt_controller/                      # Av İHA kontrolü ROS 2 paketi (Python)
    │   ├── package.xml
    │   ├── setup.py
    │   ├── setup.cfg
    │   ├── config/
    │   │   └── hunt_params.yaml
    │   └── hunt_controller/
    │       ├── __init__.py
    │       └── hunt_node.py                  # Av İHA kontrol node'u
    │
    └── aerial_interceptor/                   # Mevcut iskelet paket (tasfiye edilecek)
        ├── CMakeLists.txt
        └── package.xml

~/PX4-Autopilot/
└── Tools/simulation/gz/models/
    └── rc_cessna_cam/                        # Kameralı Cessna modeli
        ├── model.config
        └── model.sdf
```

---

## 6. ROS 2 Topic Haritası

> **Not:** Multi-vehicle modunda topic'ler namespace'li olur: `/px4_1/fmu/...` (Avcı), `/px4_2/fmu/...` (Av #1), vb.

### Avcı İHA (Instance 1 — `/px4_1/...`)

| Topic                                 | Mesaj Tipi                         | Yön            | Açıklama                                      |
| ------------------------------------- | ---------------------------------- | -------------- | --------------------------------------------- |
| `/camera/image_raw`                   | `sensor_msgs/msg/Image`            | Gazebo→Vision  | Kamera ham görüntüsü                          |
| `/interceptor/target`                 | `geometry_msgs/msg/PointStamped`   | Vision→Control | Hedef piksel koordinatları (u,v) + confidence |
| `/px4_1/fmu/in/offboard_control_mode` | `px4_msgs/msg/OffboardControlMode` | Control→PX4    | Offboard mod yapılandırması                   |
| `/px4_1/fmu/in/trajectory_setpoint`   | `px4_msgs/msg/TrajectorySetpoint`  | Control→PX4    | Velocity hedefi                               |
| `/px4_1/fmu/in/vehicle_command`       | `px4_msgs/msg/VehicleCommand`      | Control→PX4    | Arm/disarm, mod değişikliği                   |
| `/px4_1/fmu/out/vehicle_odometry`     | `px4_msgs/msg/VehicleOdometry`     | PX4→Control    | İHA konum ve hız bilgisi                      |

### Av İHA (Instance 2 — `/px4_2/...`)

| Topic                                 | Mesaj Tipi                         | Yön      | Açıklama                    |
| ------------------------------------- | ---------------------------------- | -------- | --------------------------- |
| `/px4_2/fmu/in/offboard_control_mode` | `px4_msgs/msg/OffboardControlMode` | Hunt→PX4 | Offboard mod yapılandırması |
| `/px4_2/fmu/in/trajectory_setpoint`   | `px4_msgs/msg/TrajectorySetpoint`  | Hunt→PX4 | Velocity hedefi             |
| `/px4_2/fmu/in/vehicle_command`       | `px4_msgs/msg/VehicleCommand`      | Hunt→PX4 | Arm/disarm, mod değişikliği |
| `/px4_2/fmu/out/vehicle_odometry`     | `px4_msgs/msg/VehicleOdometry`     | PX4→Hunt | İHA konum ve hız bilgisi    |
| `/px4_2/fmu/out/vehicle_status`       | `px4_msgs/msg/VehicleStatus`       | PX4→Hunt | İHA durumu (arm, mod, vb.)  |

---

## 7. Bağımlılıklar

### ROS 2 Paket Bağımlılıkları

- `rclcpp` — ROS 2 C++ istemci kütüphanesi
- `std_msgs` — Standart mesaj tipleri
- `sensor_msgs` — Kamera görüntüsü mesajları
- `geometry_msgs` — Geometrik mesajlar (PointStamped, vb.)
- `cv_bridge` — ROS Image ↔ OpenCV Mat dönüşümü
- `image_transport` — Sıkıştırılmış görüntü taşıma
- `px4_msgs` — PX4 uçuş kontrolcüsü mesaj tipleri

### Harici Bağımlılıklar

- OpenCV 4.x
- ONNX Runtime (C++ API) — YOLO model inference
- PX4 Autopilot (SITL)
- Gazebo Sim (gz-sim)
- ros_gz_bridge

---

## 8. Gazebo Model Bilgisi

**Model adı:** `rc_cessna_cam`
**Konum:** `~/PX4-Autopilot/Tools/simulation/gz/models/rc_cessna_cam/`

- Mevcut `rc_cessna` sabit kanatlı modelini `<include merge='true'>` ile baz alır
- `camera_link` (burun altı, `0.18 0 -0.05`) üzerine monte edilmiş kamera sensörü
- Kamera: 640×480, 30 FPS, ~80° FOV
- `ros_gz_bridge` ile görüntü ROS 2'ye aktarılır

---

## 9. Çalıştırma Prosedürü

### Tek İHA (Eski Yöntem)

```bash
./launch_sim.sh                    # Tek İHA simülasyonu
./launch_sim.sh --build            # Önce derle, sonra başlat
```

### Multi-İHA (Önerilen)

```bash
./launch_multi_sim.sh              # 1 avcı + 1 av
./launch_multi_sim.sh --targets 2  # 1 avcı + 2 av
./launch_multi_sim.sh --build      # Önce derle, sonra başlat
./launch_multi_sim.sh --no-vision  # Vision node olmadan
./launch_multi_sim.sh --no-hunt    # Hunt controller olmadan
./launch_multi_sim.sh --no-auto-takeoff # Otomatik kalkış yapmadan (sadece simülasyon)
```

### Instance Yapısı

| Instance | Model         | Namespace     | Rol         |
| -------- | ------------- | ------------- | ----------- |
| 1        | rc_cessna_cam | `/px4_1/fmu/` | Avcı İHA    |
| 2        | rc_cessna     | `/px4_2/fmu/` | Av İHA #1   |
| 3        | rc_cessna     | `/px4_3/fmu/` | Av İHA #2   |
| ...      | rc_cessna     | `/px4_N/fmu/` | Av İHA #N-1 |

---

## 10. Kodlama Kuralları

- **Dil:** C++17 (projenin tamamı C++)
- **Build:** `ament_cmake` + `colcon`
- **Derleyici uyarıları:** `-Wall -Wextra -Wpedantic`
- **Paket yapısı:** 2 ayrı paket (vision + control)
- **Header'lar:** `include/<paket_adı>/` altında
- **Node isimlendirme:** snake_case (`vision_node`, `control_node`)
- **Parametre yönetimi:** `config/*.yaml` üzerinden ROS 2 parametreleri

---

## 11. Geliştirme Aşamaları

| #   | Aşama                                   | Durum     |
| --- | --------------------------------------- | --------- |
| 1   | Kamera görüntüsünü al ve ekrana bas     | `DONE ✅` |
| 2   | YOLO/ONNX entegrasyonu + İHA tespiti    | `DONE ✅` |
| 2.5 | Multi-İHA simülasyon ortamı + hunt ctrl | `DONE ✅` |
| 3   | Offboard mod + Devriye (orbit) kontrolü | `SONRAKİ` |
| 4   | PID takip (pursuit) algoritması         | `TODO`    |
| 5   | Launch dosyası + tam entegrasyon        | `TODO`    |
