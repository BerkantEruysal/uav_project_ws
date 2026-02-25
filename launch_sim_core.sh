#!/usr/bin/env bash
# =============================================================================
#  Aerial Interceptor — Sadece Simülasyon Ortamı Başlatma Script'i
#
#  Sadece simülasyon ve köprüleri ayrı terminal sekmelerinde başlatır:
#    1. PX4 SITL (Gazebo ile)
#    2. Micro XRCE-DDS Agent (PX4 ↔ ROS 2)
#    3. ros_gz_bridge (Gazebo kamera → ROS 2)
#
#  Kullanım:
#    ./launch_sim_core.sh              # Direkt başlat
#    ./launch_sim_core.sh --build      # Önce colcon build yap, sonra başlat
# =============================================================================

set -eo pipefail

# ─────────────────────────────────────────────────────────────────────────────
#  YAPILANDIRMA DEĞİŞKENLERİ — İhtiyaca göre değiştirin
# ─────────────────────────────────────────────────────────────────────────────

# Workspace ve proje yolları
ROS2_WS="$HOME/uav_project_ws"
PX4_DIR="$HOME/PX4-Autopilot"

# PX4 SITL hedefi (airframe_model)
PX4_TARGET="px4_sitl"
GZ_MODEL="gz_rc_cessna_cam"

# Gazebo kamera → ROS 2 köprü topic'i
GZ_CAMERA_TOPIC="/world/default/model/rc_cessna_cam_0/link/camera_link/sensor/camera/image"

# ros_gz_bridge çıkış topic tipi
BRIDGE_MSG_TYPES="sensor_msgs/msg/Image@gz.msgs.Image"

# PX4 SITL + Gazebo başladıktan sonra bekleme süresi (saniye)
PX4_STARTUP_WAIT=15

# MicroXRCEAgent başladıktan sonra bekleme süresi (saniye)
AGENT_STARTUP_WAIT=3

# ─────────────────────────────────────────────────────────────────────────────
#  RENKLER ve YARDIMCI FONKSİYONLAR
# ─────────────────────────────────────────────────────────────────────────────

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

info()  { echo -e "${CYAN}[INFO]${NC}  $*"; }
ok()    { echo -e "${GREEN}[OK]${NC}    $*"; }
warn()  { echo -e "${YELLOW}[WARN]${NC}  $*"; }
err()   { echo -e "${RED}[ERROR]${NC} $*"; }

# ─────────────────────────────────────────────────────────────────────────────
#  ARGÜMAN İŞLEME
# ─────────────────────────────────────────────────────────────────────────────

DO_BUILD=false

for arg in "$@"; do
    case "$arg" in
        --build)     DO_BUILD=true ;;
    esac
done

# ─────────────────────────────────────────────────────────────────────────────
#  ÖN KONTROLLER
# ─────────────────────────────────────────────────────────────────────────────

info "Ön kontroller yapılıyor..."

# PX4 dizini kontrolü
if [ ! -d "$PX4_DIR" ]; then
    err "PX4 dizini bulunamadı: $PX4_DIR"
    exit 1
fi

# ROS 2 workspace kontrolü
if [ ! -d "$ROS2_WS" ]; then
    err "ROS 2 workspace bulunamadı: $ROS2_WS"
    exit 1
fi

# MicroXRCEAgent kontrolü
if ! command -v MicroXRCEAgent &> /dev/null; then
    err "MicroXRCEAgent bulunamadı. Lütfen kurun."
    exit 1
fi

# gnome-terminal kontrolü
if ! command -v gnome-terminal &> /dev/null; then
    err "gnome-terminal bulunamadı. Lütfen kurun veya script'i kendi terminalinize göre düzenleyin."
    exit 1
fi

ok "Ön kontroller başarılı."

# ─────────────────────────────────────────────────────────────────────────────
#  ROS 2 SOURCE KOMUTU
# ─────────────────────────────────────────────────────────────────────────────

# ROS 2 Humble setup
ROS2_SETUP="/opt/ros/humble/setup.bash"
WS_SETUP="$ROS2_WS/install/setup.bash"

# Her terminal sekmesinde çalıştırılacak source komutları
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
    # Build sonrası workspace setup'ı güncelle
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

echo ""
echo "╔══════════════════════════════════════════════════════════════╗"
echo "║           🚀 Çekirdek Simülasyon Ortamı Başlatılıyor...    ║"
echo "╚══════════════════════════════════════════════════════════════╝"
echo ""

# ── 1. PX4 SITL + Gazebo ─────────────────────────────────────────────────────

info "[1/3] PX4 SITL + Gazebo başlatılıyor..."

gnome-terminal --tab --title="PX4 SITL" -- bash -c "
    echo '🛩️  PX4 SITL başlatılıyor...'
    cd $PX4_DIR && make $PX4_TARGET $GZ_MODEL;
    echo '⚠️  PX4 kapandı. Çıkmak için Enter a basın.';
    read
" &
PIDS+=($!)

info "PX4 SITL + Gazebo'nun başlaması bekleniyor (${PX4_STARTUP_WAIT}s)..."
sleep "$PX4_STARTUP_WAIT"
ok "PX4 bekleme süresi tamamlandı."

# ── 2. Micro XRCE-DDS Agent ──────────────────────────────────────────────────

info "[2/3] MicroXRCEAgent başlatılıyor..."

gnome-terminal --tab --title="XRCE-DDS Agent" -- bash -c "
    echo '🔗 MicroXRCEAgent başlatılıyor (UDP port 8888)...'
    MicroXRCEAgent udp4 -p 8888;
    echo '⚠️  Agent kapandı. Çıkmak için Enter a basın.';
    read
" &
PIDS+=($!)

info "MicroXRCEAgent bekleniyor (${AGENT_STARTUP_WAIT}s)..."
sleep "$AGENT_STARTUP_WAIT"
ok "MicroXRCEAgent başlatıldı."

# ── 3. ros_gz_bridge ─────────────────────────────────────────────────────────

info "[3/3] ros_gz_bridge başlatılıyor..."

gnome-terminal --tab --title="GZ Bridge" -- bash -c "
    $SOURCE_CMD
    echo '🌉 ros_gz_bridge başlatılıyor...'
    echo '   Topic: $GZ_CAMERA_TOPIC'
    ros2 run ros_gz_bridge parameter_bridge \\
        '${GZ_CAMERA_TOPIC}@${BRIDGE_MSG_TYPES}';
    echo '⚠️  Bridge kapandı. Çıkmak için Enter a basın.';
    read
" &
PIDS+=($!)

sleep 2
ok "ros_gz_bridge başlatıldı."

# ─────────────────────────────────────────────────────────────────────────────
#  ÖZET ve BEKLEME
# ─────────────────────────────────────────────────────────────────────────────

echo ""
echo "╔══════════════════════════════════════════════════════════════╗"
echo "║           ✅ Çekirdek Bileşenler Başlatıldı!               ║"
echo "╠══════════════════════════════════════════════════════════════╣"
echo "║  1. PX4 SITL + Gazebo      ✔                               ║"
echo "║  2. MicroXRCEAgent         ✔                               ║"
echo "║  3. ros_gz_bridge          ✔                               ║"
echo "╠══════════════════════════════════════════════════════════════╣"
echo "║  Kapatmak için: Ctrl+C                                     ║"
echo "╚══════════════════════════════════════════════════════════════╝"
echo ""

# Ana script'i canlı tut (Ctrl+C ile cleanup tetiklenir)
wait
