#!/usr/bin/env bash
# =============================================================================
#  Aerial Interceptor — Simülasyon Temizlik Script'i
#
#  Yanlışlıkla kapanan veya arka planda takılı kalan simülasyon 
#  sürecindeki tüm process'leri (PX4, Gazebo, XRCE-DDS, ROS 2 node'ları) 
#  bulup zorla (SIGKILL) sonlandırır.
# =============================================================================

echo "🧹 Simülasyon process'leri temizleniyor..."

# Tam isimle eşleşen process'leri bul ve sonlandır
PROCESSES=(
    "px4"
    "MicroXRCEAgent"
    "ros_gz_bridge"
    "vision_node"
    "ruby"  # Gazebo Sim
    "gz"    # Gazebo Sim
)

for p in "${PROCESSES[@]}"; do
    if pgrep -x "$p" > /dev/null; then
        echo "   🔪 Sonlandırılıyor (killall): $p"
        killall -9 "$p" 2>/dev/null || true
    fi
done

# Parametre veya dosya adı ile çalışan script'leri/node'ları bul ve sonlandır
PATTERN_PROCESSES=(
    "hunt_node"
    "ros_gz_bridge"
    "interceptor_vision"
    "interceptor_node"
    "px4_sitl"
)

for p in "${PATTERN_PROCESSES[@]}"; do
    if pgrep -f "$p" > /dev/null; then
        echo "   🔪 Sonlandırılıyor (pkill): $p"
        pkill -9 -f "$p" 2>/dev/null || true
    fi
done

echo "✅ Temizlik tamamlandı. Eğer arka planda açık kalan gnome-terminal pencereleri varsa, onları da kapatabilirsiniz."
