#!/usr/bin/env bash
# ==============================================================================
#  MENU CHẠY TRÌNH DIỄN ĐỒ ÁN KHI BẢO VỆ TRƯỚC HỘI ĐỒNG
#  Đề tài: Mô phỏng cánh tay robot 4 bậc tự do phân loại hoa quả (ROS 2 + YOLOv8n)
# ==============================================================================
set -eo pipefail

ROOT_DIR="$(cd "$(dirname "$(realpath "$0")")" && pwd)"
cd "$ROOT_DIR"

cleanup_gazebo() {
    echo "[INFO] Đang dọn sạch tiến trình Gazebo / ROS 2 cũ..."
    pkill -9 -f "[i]gn gazebo" 2>/dev/null || true
    pkill -9 -f "[r]uby.*gazebo" 2>/dev/null || true
    pkill -9 -f "[p]arameter_bridge" 2>/dev/null || true
    pkill -9 -f "[r]obot_state_publisher" 2>/dev/null || true
    pkill -9 -f "[d]etection_viewer" 2>/dev/null || true
    pkill -9 -f "[a]i_sort.py" 2>/dev/null || true
    sleep 1
    echo "[OK] Đã dọn sạch."
}

setup_ros() {
    source /opt/ros/humble/setup.bash
    if [ ! -f "$ROOT_DIR/install/setup.bash" ]; then
        echo "[INFO] Chưa có thư mục install/, đang biên dịch colcon..."
        colcon build --symlink-install
    fi
    source "$ROOT_DIR/install/setup.bash"
}

pause_key() {
    echo ""
    read -rp "Nhấn [Enter] để quay lại menu..." _
}

while true; do
    clear 2>/dev/null || true
    echo "========================================================================"
    echo "   TRÌNH DIỄN ĐỒ ÁN: ROBOT 4 BẬC TỰ DO PHÂN LOẠI HOA QUẢ (YOLOv8n)"
    echo "========================================================================"
    echo "  [1] Chạy mô phỏng phân loại ĐỦ 5 QUẢ (Gazebo GUI + Camera YOLOv8n)"
    echo "  [2] Chạy mô phỏng NHANH 2 QUẢ (khi thầy cần xem nhanh)"
    echo "  [3] Chạy mô phỏng 5 quả (chế độ đồ họa phần mềm - dự phòng lỗi GPU)"
    echo "  [4] Kiểm chứng Động học thuận - nghịch 1.000 điểm (test_kinematics.py)"
    echo "  [5] Chạy đối chứng YOLOv8n vs. Màu sắc HSV + Hình dạng (225 ảnh test)"
    echo "  [6] Vẽ lại 3 đồ thị quỹ đạo khớp, TCP 3D & sai số pha (plot_results.py)"
    echo "  [7] Dọn sạch toàn bộ tiến trình Gazebo / ROS 2 chạy ngầm"
    echo "  [0] Thoát"
    echo "========================================================================"
    read -rp "Chọn chức năng [0-7]: " choice
    echo ""

    case "$choice" in
        1)
            cleanup_gazebo
            echo "[INFO] Khởi chạy Gazebo GUI + YOLOv8n phân loại 5 quả (nhấn Ctrl+C để dừng)..."
            COUNT=5 VIZ=true HEADLESS=false bash "$ROOT_DIR/demo.sh" || true
            cleanup_gazebo
            pause_key
            ;;
        2)
            cleanup_gazebo
            echo "[INFO] Khởi chạy nhanh Gazebo GUI + YOLOv8n phân loại 2 quả (nhấn Ctrl+C để dừng)..."
            COUNT=2 VIZ=true HEADLESS=false bash "$ROOT_DIR/demo.sh" || true
            cleanup_gazebo
            pause_key
            ;;
        3)
            cleanup_gazebo
            echo "[INFO] Khởi chạy chế độ phần mềm LIBGL_ALWAYS_SOFTWARE=1 (nhấn Ctrl+C để dừng)..."
            LIBGL_ALWAYS_SOFTWARE=1 COUNT=5 VIZ=true HEADLESS=false bash "$ROOT_DIR/demo.sh" || true
            cleanup_gazebo
            pause_key
            ;;
        4)
            setup_ros
            echo "[INFO] Đang kiểm chứng động học thuận - nghịch (FK-IK-FK)..."
            python3 "$ROOT_DIR/src/fruit_robot_description/scripts/test_kinematics.py"
            pause_key
            ;;
        5)
            echo "[INFO] Đang chạy đối chứng YOLOv8n vs. OpenCV (HSV + Hình dạng)..."
            python3 "$ROOT_DIR/compare_yolo_vs_hsv.py"
            echo "[OK] Đã lưu biểu đồ tại: $ROOT_DIR/figures/fig4_so_sanh_yolo_hsv.png"
            pause_key
            ;;
        6)
            echo "[INFO] Đang vẽ lại các đồ thị Chương 4..."
            python3 "$ROOT_DIR/plot_results.py"
            echo "[OK] Đã xuất 3 đồ thị trong thư mục: $ROOT_DIR/figures/"
            pause_key
            ;;
        7)
            cleanup_gazebo
            pause_key
            ;;
        0)
            echo "Đã thoát menu trình diễn. Chúc bạn bảo vệ đồ án đạt điểm cao!"
            exit 0
            ;;
        *)
            echo "[CẢNH BÁO] Lựa chọn không hợp lệ, vui lòng chọn số từ 0 đến 7."
            sleep 1
            ;;
    esac
done
