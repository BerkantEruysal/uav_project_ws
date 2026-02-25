#!/usr/bin/env bash
# =============================================================================
#  Sadece interceptor_control node'unu çalıştıran script
#
#  Kullanım:
#    ./launch_interceptor.sh              # Önce colcon build yap, sonra başlat
# =============================================================================

set -eo pipefail

ROS2_WS="$HOME/uav_project_ws"
ROS2_SETUP="/opt/ros/humble/setup.bash"
WS_SETUP="$ROS2_WS/install/setup.bash"

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

info()  { echo -e "${CYAN}[INFO]${NC}  $*"; }
ok()    { echo -e "${GREEN}[OK]${NC}    $*"; }
warn()  { echo -e "${YELLOW}[WARN]${NC}  $*"; }
err()   { echo -e "${RED}[ERROR]${NC} $*"; }

if [ ! -d "$ROS2_WS" ]; then
    err "ROS 2 workspace bulunamadı: $ROS2_WS"
    exit 1
fi

info "interceptor_control paketi için colcon build başlatılıyor..."
(
    cd "$ROS2_WS"
    source "$ROS2_SETUP"
    colcon build --packages-select interceptor_control --symlink-install
)
ok "colcon build tamamlandı."

info "Ortam değişkenleri ayarlanıyor..."
source "$ROS2_SETUP"
if [ -f "$WS_SETUP" ]; then
    source "$WS_SETUP"
else
    warn "Workspace setup dosyası bulunamadı, build yapmamış olabilirsiniz. Devam ediliyor..."
fi

echo ""
echo -e "${CYAN}╔══════════════════════════════════════════════════════════════╗${NC}"
echo -e "${CYAN}║           🚀 Interceptor Node Başlatılıyor...                ║${NC}"
echo -e "${CYAN}╚══════════════════════════════════════════════════════════════╝${NC}"
echo ""

ros2 run interceptor_control interceptor_node
