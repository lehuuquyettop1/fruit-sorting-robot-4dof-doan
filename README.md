# Hệ thống cánh tay robot 4 bậc tự do phân loại hoa quả ứng dụng trí tuệ nhân tạo

Đồ án môn học **Robot và Trí tuệ nhân tạo** — Thiết kế, mô phỏng cánh tay robot 4 bậc tự do (4R) kết hợp tay gắp song song 2 ngón, camera RGB-D cố định và mô hình học sâu **YOLOv8n** trên nền tảng **ROS 2 Humble + Gazebo Fortress**.

## Tính năng chính
- **Mô hình robot 4-DOF (4R) + tay gắp song song 2 ngón** (`src/fruit_robot_description`): kiểu dáng cobot công nghiệp, điều khiển vị trí (`ros2_control`).
- **Khu vực làm việc & 5 loại hoa quả 3D** (`src/fruit_robot_gazebo_v1`): cam, lê, xoài, táo, thanh long đặt trên bàn thao tác cùng 5 khay phân loại theo màu, khung treo camera RGB-D và tủ điều khiển HMI.
- **Nhận diện AI & đối chứng cổ điển**:
  - **YOLOv8n** (`models/yolov8n_v26.pt`): đạt Precision 100%, Recall 100%, F1 100% trên 225 ảnh kiểm thử.
  - **Bộ đối chứng OpenCV (màu sắc HSV + hình dạng)** (`compare_yolo_vs_hsv.py`): đạt 96,75% F1.
- **Định vị 3D RGB-D & chu trình gắp – đặt tự động**: mô hình camera lỗ kim (Pinhole) + `TF2`, động học thuận–nghịch đại số, lập quỹ đạo đa thức bậc ba (khớp & Descartes).

## Yêu cầu môi trường
- Ubuntu 22.04 LTS
- ROS 2 Humble + Gazebo Fortress (`ros-humble-ros-gz`, `ros-humble-ros2-control`, `ros-humble-ros2-controllers`)
- Python 3.10+: `ultralytics`, `opencv-python`, `numpy`, `matplotlib`

## Cách chạy nhanh

### 1. Biên dịch và chạy mô phỏng phân loại 5 quả tự động
```bash
bash demo.sh
```
*(Nếu lỗi hiển thị đồ họa OpenGL, chạy: `LIBGL_ALWAYS_SOFTWARE=1 bash demo.sh`; test nhanh 2 quả: `COUNT=2 bash demo.sh`)*

### 2. Chạy thực nghiệm đối chứng YOLOv8n vs. Màu sắc HSV + Hình dạng
```bash
python3 compare_yolo_vs_hsv.py
```

### 3. Vẽ biểu đồ kết quả & kiểm chứng động học
```bash
python3 plot_results.py
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 src/fruit_robot_gazebo_v1/scripts/test_kinematics.py
```

## Cấu trúc thư mục
- `src/fruit_robot_description/`: mô hình URDF/Xacro robot 4-DOF và cấu hình RViz2.
- `src/fruit_robot_gazebo_v1/`: thế giới Gazebo SDF, mô hình 3D hoa quả & khu vực làm việc, trọng số YOLOv8n, script động học, định vị RGB-D và chu trình phân loại.
- `compare_yolo_vs_hsv.py`: script đối chứng YOLOv8n và OpenCV (HSV + hình dạng).
- `plot_results.py` & `figures/`: script và biểu đồ kết quả mô phỏng.
- `demo.sh`: script khởi chạy nhanh toàn bộ hệ thống.
