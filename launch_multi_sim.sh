#!/usr/bin/env bash
# =============================================================================
#  Aerial Interceptor — Multi-Vehicle Simülasyon Başlatma Script'i
#
#  Birden fazla PX4 SITL instance'ı ile multi-İHA simülasyonu başlatır:
#    1. PX4 SITL Instance 1 — Avcı İHA (rc_cessna_cam, kameralı)
#    2. PX4 SITL Instance 2..N — Av İHA'lar (rc_cessna, kamerasız)
#    3. Micro XRCE-DDS Agent (tüm instance'lar için tek agent)
#    4. ros_gz_bridge (Avcı kamerası → ROS 2)
#    5. Vision Node (interceptor_vision)
#    6. Interceptor Control Node (FSM + PN guidance)
#    7. Hunt Controller (Av İHA kontrolü)
#    8. Radar Simulator (Av İHA konumunu gürültülü yayınlar)
#
#  Kullanım:
#    ./launch_multi_sim.sh                    # 1 avcı + 1 av ile başlat
#    ./launch_multi_sim.sh --targets 2        # 1 avcı + 2 av ile başlat
#    ./launch_multi_sim.sh --build            # Önce colcon build yap
#    ./launch_multi_sim.sh --no-vision        # Vision node olmadan
#    ./launch_multi_sim.sh --no-control       # Interceptor control olmadan
#    ./launch_multi_sim.sh --no-hunt          # Hunt controller'ı başlatma
#    ./launch_multi_sim.sh --help             # Yardım mesajı
# =============================================================================

set -euo pipefail

# ─────────────────────────────────────────────────────────────────────────────
#  YAPILANDIRMA DEĞİŞKENLERİ
# ─────────────────────────────────────────────────────────────────────────────

# Workspace ve proje yolları
ROS2_WS="$HOME/uav_project_ws"
PX4_DIR="$HOME/PX4-Autopilot"
PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"

# Avcı İHA (Instance 1)
HUNTER_AUTOSTART=4022           # gz_rc_cessna_cam airframe
HUNTER_MODEL="gz_rc_cessna_cam"

# Av İHA (Instance 2+)
TARGET_AUTOSTART=4003           # gz_rc_cessna airframe
TARGET_MODEL="gz_rc_cessna"

# Av İHA spawn konumları (her biri "x,y,z,roll,pitch,yaw")
# İndeks 0 → instance 2, İndeks 1 → instance 3, ...
TARGET_POSES=(
    "200,200,0.5,0,0,0.7"
    "-200,200,0.5,0,0,-0.7"
    "200,-200,0.5,0,0,2.4"
    "-200,-200,0.5,0,0,3.1"
)

# Gazebo kamera topic'i (Avcı İHA)
# Not: Instance 1 olduğu için model adı rc_cessna_cam_1 olur
GZ_CAMERA_TOPIC="/world/default/model/rc_cessna_cam_1/link/camera_link/sensor/camera/image"
BRIDGE_MSG_TYPES="sensor_msgs/msg/Image@gz.msgs.Image"

# Bekleme süreleri (saniye)
PX4_FIRST_WAIT=15     # İlk PX4 + Gazebo başlatma
PX4_EXTRA_WAIT=8      # Ek PX4 instance'ları
AGENT_WAIT=3          # XRCE-DDS agent

# ─────────────────────────────────────────────────────────────────────────────
#  RENKLER ve YARDIMCI FONKSİYONLAR
# ─────────────────────────────────────────────────────────────────────────────

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
MAGENTA='\033[0;35m'
NC='\033[0m'

info()  { echo -e "${CYAN}[INFO]${NC}  $*"; }
ok()    { echo -e "${GREEN}[OK]${NC}    $*"; }
warn()  { echo -e "${YELLOW}[WARN]${NC}  $*"; }
err()   { echo -e "${RED}[ERROR]${NC} $*"; }
hunt()  { echo -e "${MAGENTA}[HUNT]${NC} $*"; }

# ─────────────────────────────────────────────────────────────────────────────
#  YARDIM MESAJI
# ─────────────────────────────────────────────────────────────────────────────

show_help() {
    echo ""
    echo "╔══════════════════════════════════════════════════════════════╗"
    echo "║    Aerial Interceptor — Multi-Vehicle Simülasyon Başlatıcı  ║"
    echo "╚══════════════════════════════════════════════════════════════╝"
    echo ""
    echo "Kullanım: $0 [SEÇENEKLER]"
    echo ""
    echo "Seçenekler:"
    echo "  --targets N     Av İHA sayısı (varsayılan: 1, max: 4)"
    echo "  --build         Başlatmadan önce colcon build çalıştır"
    echo "  --no-vision     Vision node'u başlatma"
    echo "  --no-control    Interceptor control node'u başlatma"
    echo "  --no-hunt       Hunt controller'ı başlatma"
    echo "  --no-radar      Radar simulator'ı başlatma"
    echo "  --no-auto-takeoff Otomatik kalkışı devre dışı bırakır"
    echo "  --help          Bu yardım mesajını göster"
    echo ""
    echo "Örnekler:"
    echo "  $0                       # 1 avcı + 1 av"
    echo "  $0 --targets 2           # 1 avcı + 2 av"
    echo "  $0 --build --targets 3   # Derle + 1 avcı + 3 av"
    echo ""
    echo "Instance Yapısı:"
    echo "  Instance 1 → Avcı İHA (rc_cessna_cam)  → /px4_1/fmu/..."
    echo "  Instance 2 → Av İHA #1 (rc_cessna)     → /px4_2/fmu/..."
    echo "  Instance 3 → Av İHA #2 (rc_cessna)     → /px4_3/fmu/..."
    echo ""
}

# ─────────────────────────────────────────────────────────────────────────────
#  ARGÜMAN İŞLEME
# ─────────────────────────────────────────────────────────────────────────────

DO_BUILD=false
LAUNCH_VISION=true
LAUNCH_CONTROL=true
LAUNCH_HUNT=true
LAUNCH_RADAR=true
AUTO_TAKEOFF=true
NUM_TARGETS=1

while [[ $# -gt 0 ]]; do
    case "$1" in
        --build)      DO_BUILD=true; shift ;;
        --no-vision)  LAUNCH_VISION=false; shift ;;
        --no-control) LAUNCH_CONTROL=false; shift ;;
        --no-hunt)    LAUNCH_HUNT=false; shift ;;
        --no-radar)   LAUNCH_RADAR=false; shift ;;
        --no-auto-takeoff) AUTO_TAKEOFF=false; shift ;;
        --targets)
            if [[ -n "${2:-}" && "$2" =~ ^[0-9]+$ ]]; then
                NUM_TARGETS=$2
                if [ "$NUM_TARGETS" -lt 1 ] || [ "$NUM_TARGETS" -gt 4 ]; then
                    err "Av İHA sayısı 1-4 arasında olmalıdır."
                    exit 1
                fi
                shift 2
            else
                err "--targets bir sayı gerektirir (1-4)"
                exit 1
            fi
            ;;
        --help|-h)    show_help; exit 0 ;;
        *)            err "Bilinmeyen argüman: $1"; show_help; exit 1 ;;
    esac
done

TOTAL_VEHICLES=$((1 + NUM_TARGETS))
TOTAL_STEPS=$((3 + NUM_TARGETS))  # PX4 instances + agent + bridge
[ "$LAUNCH_VISION" = true ]  && TOTAL_STEPS=$((TOTAL_STEPS + 1))
[ "$LAUNCH_CONTROL" = true ] && TOTAL_STEPS=$((TOTAL_STEPS + 1))
[ "$LAUNCH_HUNT" = true ]    && TOTAL_STEPS=$((TOTAL_STEPS + NUM_TARGETS))
[ "$LAUNCH_RADAR" = true ]   && TOTAL_STEPS=$((TOTAL_STEPS + NUM_TARGETS))

# ─────────────────────────────────────────────────────────────────────────────
#  ÖN KONTROLLER
# ─────────────────────────────────────────────────────────────────────────────

info "Ön kontroller yapılıyor..."

if [ ! -d "$PX4_DIR" ]; then
    err "PX4 dizini bulunamadı: $PX4_DIR"
    exit 1
fi

if [ ! -f "$PX4_BIN" ]; then
    err "PX4 SITL binary bulunamadı: $PX4_BIN"
    err "Önce 'cd $PX4_DIR && make px4_sitl' çalıştırın."
    exit 1
fi

if [ ! -d "$ROS2_WS" ]; then
    err "ROS 2 workspace bulunamadı: $ROS2_WS"
    exit 1
fi

if ! command -v MicroXRCEAgent &> /dev/null; then
    err "MicroXRCEAgent bulunamadı. Lütfen kurun."
    exit 1
fi

if ! command -v gnome-terminal &> /dev/null; then
    err "gnome-terminal bulunamadı."
    exit 1
fi

ok "Ön kontroller başarılı. Toplam araç: $TOTAL_VEHICLES (1 avcı + $NUM_TARGETS av)"

# ─────────────────────────────────────────────────────────────────────────────
#  ROS 2 SOURCE KOMUTU
# ─────────────────────────────────────────────────────────────────────────────

ROS2_SETUP="/opt/ros/humble/setup.bash"
WS_SETUP="$ROS2_WS/install/setup.bash"

SOURCE_CMD="source $ROS2_SETUP"
if [ -f "$WS_SETUP" ]; then
    SOURCE_CMD="$SOURCE_CMD && source $WS_SETUP"
fi

# ─────────────────────────────────────────────────────────────────────────────
#  COLCON BUILD (opsiyonel)
# ─────────────────────────────────────────────────────────────────────────────

if [ "$DO_BUILD" = true ]; then
    info "colcon build başlatılıyor..."
    (
        cd "$ROS2_WS"
        source "$ROS2_SETUP"
        colcon build --symlink-install
    )
    ok "colcon build tamamlandı."
    SOURCE_CMD="source $ROS2_SETUP && source $WS_SETUP"
fi

# ─────────────────────────────────────────────────────────────────────────────
#  PID TAKİBİ ve TEMİZLİK
# ─────────────────────────────────────────────────────────────────────────────

PIDS=()

cleanup() {
    echo ""
    warn "Kapatma sinyali alındı. Tüm işlemler durduruluyor..."
    for pid in "${PIDS[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill "$pid" 2>/dev/null || true
        fi
    done
    ok "Temizlik tamamlandı."
    exit 0
}

trap cleanup SIGINT SIGTERM

# ─────────────────────────────────────────────────────────────────────────────
#  BİLEŞENLERİ BAŞLAT
# ─────────────────────────────────────────────────────────────────────────────

LOG_DIR="$ROS2_WS/logs/run_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"
ok "Loglar şu dizine kaydedilecek: $LOG_DIR"

STEP=0

echo ""
echo "╔══════════════════════════════════════════════════════════════╗"
echo "║      🚀 Multi-Vehicle Simülasyon Ortamı Başlatılıyor...    ║"
echo "║                                                            ║"
echo "║      Avcı İHA: 1 × rc_cessna_cam (kameralı)               ║"
printf "║      Av İHA  : %d × rc_cessna    (kamerasız)               ║\n" "$NUM_TARGETS"
echo "╚══════════════════════════════════════════════════════════════╝"
echo ""

# ── 1. PX4 Instance 1 — Avcı İHA (Gazebo server'ı da başlatır) ───────────

STEP=$((STEP + 1))
info "[$STEP] PX4 Instance 1 — Avcı İHA (rc_cessna_cam) başlatılıyor..."

gnome-terminal --tab --title="PX4 #1 (Avcı)" -- bash -c "
    (
        echo '🛩️  PX4 Instance 1 — Avcı İHA başlatılıyor...'
        cd $PX4_DIR && \
        PX4_SYS_AUTOSTART=$HUNTER_AUTOSTART \
        PX4_SIM_MODEL=$HUNTER_MODEL \
        $PX4_BIN -i 1
    ) 2>&1 | tee '$LOG_DIR/px4_1_avci.log'
    echo '⚠️  PX4 Instance 1 kapandı. Çıkmak için Enter a basın.'
    read
" &
PIDS+=($!)

info "PX4 + Gazebo'nun başlaması bekleniyor (${PX4_FIRST_WAIT}s)..."
sleep "$PX4_FIRST_WAIT"
ok "PX4 Instance 1 (Avcı) başlatıldı."

# ── 2. PX4 Instance 2..N — Av İHA'lar ────────────────────────────────────

for i in $(seq 1 "$NUM_TARGETS"); do
    INSTANCE=$((i + 1))
    POSE_INDEX=$((i - 1))
    POSE="${TARGET_POSES[$POSE_INDEX]}"

    STEP=$((STEP + 1))
    hunt "[$STEP] PX4 Instance $INSTANCE — Av İHA #$i başlatılıyor (pose: $POSE)..."

    gnome-terminal --tab --title="PX4 #$INSTANCE (Av #$i)" -- bash -c "
        (
            echo '🎯 PX4 Instance $INSTANCE — Av İHA #$i başlatılıyor...'
            cd $PX4_DIR && \
            PX4_GZ_STANDALONE=1 \
            PX4_SYS_AUTOSTART=$TARGET_AUTOSTART \
            PX4_GZ_MODEL_POSE='$POSE' \
            PX4_SIM_MODEL=$TARGET_MODEL \
            $PX4_BIN -i $INSTANCE
        ) 2>&1 | tee '$LOG_DIR/px4_${INSTANCE}_av_${i}.log'
        echo '⚠️  PX4 Instance $INSTANCE kapandı. Çıkmak için Enter a basın.'
        read
    " &
    PIDS+=($!)

    info "PX4 Instance $INSTANCE bekleniyor (${PX4_EXTRA_WAIT}s)..."
    sleep "$PX4_EXTRA_WAIT"
    ok "PX4 Instance $INSTANCE (Av #$i) başlatıldı."
done

# ── 3. Micro XRCE-DDS Agent ──────────────────────────────────────────────

STEP=$((STEP + 1))
info "[$STEP] MicroXRCEAgent başlatılıyor (tüm instance'lar için)..."

gnome-terminal --tab --title="XRCE-DDS Agent" -- bash -c "
    (
        echo '🔗 MicroXRCEAgent başlatılıyor (UDP port 8888)...'
        echo '   Bağlı instance sayısı: $TOTAL_VEHICLES'
        MicroXRCEAgent udp4 -p 8888
    ) 2>&1 | tee '$LOG_DIR/xrce_dds_agent.log'
    echo '⚠️  Agent kapandı. Çıkmak için Enter a basın.'
    read
" &
PIDS+=($!)

info "MicroXRCEAgent bekleniyor (${AGENT_WAIT}s)..."
sleep "$AGENT_WAIT"
ok "MicroXRCEAgent başlatıldı."

# ── 4. ros_gz_bridge (Avcı kamerası) ─────────────────────────────────────

STEP=$((STEP + 1))
info "[$STEP] ros_gz_bridge başlatılıyor (Avcı kamerası)..."

gnome-terminal --tab --title="GZ Bridge" -- bash -c "
    (
        $SOURCE_CMD
        echo '🌉 ros_gz_bridge başlatılıyor...'
        echo '   Topic: $GZ_CAMERA_TOPIC'
        ros2 run ros_gz_bridge parameter_bridge \\
            '${GZ_CAMERA_TOPIC}@${BRIDGE_MSG_TYPES}'
    ) 2>&1 | tee '$LOG_DIR/ros_gz_bridge.log'
    echo '⚠️  Bridge kapandı. Çıkmak için Enter a basın.'
    read
" &
PIDS+=($!)

sleep 2
ok "ros_gz_bridge başlatıldı."

# ── 5. Vision Node ───────────────────────────────────────────────────────

if [ "$LAUNCH_VISION" = true ]; then
    STEP=$((STEP + 1))
    info "[$STEP] Vision Node başlatılıyor..."

    gnome-terminal --tab --title="Vision Node" -- bash -c "
        (
            $SOURCE_CMD
            echo '👁️  Vision Node başlatılıyor...'
            ros2 run interceptor_vision vision_node \\
                --ros-args --params-file $ROS2_WS/src/interceptor_vision/config/vision_params.yaml \\
                -p camera_topic:=$GZ_CAMERA_TOPIC
        ) 2>&1 | tee '$LOG_DIR/vision_node.log'
        echo '⚠️  Vision Node kapandı. Çıkmak için Enter a basın.'
        read
    " &
    PIDS+=($!)

    ok "Vision Node başlatıldı."
fi

# ── 6. Interceptor Control Node (FSM + PN Guidance) ──────────────────────

if [ "$LAUNCH_CONTROL" = true ]; then
    STEP=$((STEP + 1))
    info "[$STEP] Interceptor Control Node başlatılıyor..."

    gnome-terminal --tab --title="Control Node" -- bash -c "
        (
            $SOURCE_CMD
            echo '🎮 Interceptor Control Node başlatılıyor...'
            echo '   FSM: ORBIT_PATROL → RADAR_INTERCEPT → VISUAL_INTERCEPT'
            ros2 run interceptor_control interceptor_control_node \\
                --ros-args --params-file $ROS2_WS/src/interceptor_control/config/control_params.yaml
        ) 2>&1 | tee '$LOG_DIR/interceptor_control.log'
        echo '⚠️  Control Node kapandı. Çıkmak için Enter a basın.'
        read
    " &
    PIDS+=($!)

    ok "Interceptor Control Node başlatıldı."
fi

# ── 7. Hunt Controller (Av İHA kontrolü) ─────────────────────────────────

if [ "$LAUNCH_HUNT" = true ]; then
    for i in $(seq 1 "$NUM_TARGETS"); do
        INSTANCE=$((i + 1))

        STEP=$((STEP + 1))
        hunt "[$STEP] Hunt Controller başlatılıyor (Av İHA #$i, instance $INSTANCE)..."

        gnome-terminal --tab --title="Hunt #$i" -- bash -c "
            (
                $SOURCE_CMD
                echo '🎯 Hunt Controller — Av İHA #$i (px4_$INSTANCE) başlatılıyor...'
                ros2 run hunt_controller hunt_node \\
                    --ros-args \\
                    -p px4_instance:=$INSTANCE \\
                    -p auto_takeoff:=$AUTO_TAKEOFF \\
                    --params-file $ROS2_WS/src/hunt_controller/config/hunt_params.yaml
            ) 2>&1 | tee '$LOG_DIR/hunt_controller_${i}.log'
            echo '⚠️  Hunt Controller #$i kapandı. Çıkmak için Enter a basın.'
            read
        " &
        PIDS+=($!)

        ok "Hunt Controller #$i başlatıldı."
    done
fi

# ── 8. Radar Simulator (Av İHA konum yayını) ────────────────────────────

if [ "$LAUNCH_RADAR" = true ]; then
    for i in $(seq 1 "$NUM_TARGETS"); do
        INSTANCE=$((i + 1))

        STEP=$((STEP + 1))
        info "[$STEP] Radar Simulator başlatılıyor (Av İHA #$i, instance $INSTANCE)..."

        gnome-terminal --tab --title="Radar #$i" -- bash -c "
            (
                $SOURCE_CMD
                echo '📡 Radar Simulator — Av İHA #$i (px4_$INSTANCE) başlatılıyor...'
                echo '   Çıktı: /radar/target_pos @ 1 Hz'
                ros2 run hunt_controller radar_simulator \\
                    --ros-args \\
                    -p target_px4_instance:=$INSTANCE
            ) 2>&1 | tee '$LOG_DIR/radar_simulator_${i}.log'
            echo '⚠️  Radar Simulator #$i kapandı. Çıkmak için Enter a basın.'
            read
        " &
        PIDS+=($!)

        ok "Radar Simulator #$i başlatıldı."
    done
fi

# ─────────────────────────────────────────────────────────────────────────────
#  ÖZET
# ─────────────────────────────────────────────────────────────────────────────

echo ""
echo "╔══════════════════════════════════════════════════════════════╗"
echo "║           ✅ Tüm Bileşenler Başlatıldı!                    ║"
echo "╠══════════════════════════════════════════════════════════════╣"
echo "║  🛩️  Avcı İHA (Instance 1)     → /px4_1/fmu/...            ║"
for i in $(seq 1 "$NUM_TARGETS"); do
    INSTANCE=$((i + 1))
    printf "║  🎯 Av İHA #%d (Instance %d)     → /px4_%d/fmu/...            ║\n" "$i" "$INSTANCE" "$INSTANCE"
done
echo "║  🔗 MicroXRCEAgent            ✔                            ║"
echo "║  🌉 ros_gz_bridge             ✔                            ║"
if [ "$LAUNCH_VISION" = true ]; then
echo "║  👁️  Vision Node               ✔                            ║"
else
echo "║  👁️  Vision Node               ⏭ (atlandı)                  ║"
fi
if [ "$LAUNCH_CONTROL" = true ]; then
echo "║  🎮 Interceptor Control       ✔                            ║"
else
echo "║  🎮 Interceptor Control       ⏭ (atlandı)                  ║"
fi
if [ "$LAUNCH_HUNT" = true ]; then
echo "║  🎯 Hunt Controller(s)        ✔                            ║"
else
echo "║  🎯 Hunt Controller           ⏭ (atlandı)                  ║"
fi
if [ "$LAUNCH_RADAR" = true ]; then
echo "║  📡 Radar Simulator(s)        ✔                            ║"
else
echo "║  📡 Radar Simulator           ⏭ (atlandı)                  ║"
fi
echo "╠══════════════════════════════════════════════════════════════╣"
echo "║  Kapatmak için: Ctrl+C                                     ║"
echo "╚══════════════════════════════════════════════════════════════╝"
echo ""
echo "Yararlı komutlar:"
echo "  ros2 topic list | grep px4_    # Tüm PX4 topic'lerini listele"
echo "  ros2 topic echo /px4_1/fmu/out/vehicle_status  # Avcı durumu"
echo "  ros2 topic echo /px4_2/fmu/out/vehicle_status  # Av #1 durumu"
echo ""

# Ana script'i canlı tut (Ctrl+C ile cleanup tetiklenir)
wait
