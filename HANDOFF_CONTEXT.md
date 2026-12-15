# HANDOFF CONTEXT — Đồ án môn học Robot và Trí tuệ nhân tạo (Đề 7)

Tệp này tóm tắt toàn bộ ngữ cảnh dự án để tiếp tục làm việc liền mạch trên máy tính khác trong Antigravity.

## 1. Thông tin chung & Đề tài
- **Trường / Khoa:** ĐH Công nghiệp Hà Nội – Trường Cơ khí – Ô tô – Khoa Cơ điện tử.
- **Lớp / Nhóm:** Robot và Trí tuệ nhân tạo – Khóa K18 – Nhóm 10 (`Lê Hữu Quyết`, `Phạm Văn Hùng`, `Phạm Quốc Huy`).
- **Giảng viên hướng dẫn:** TS. Nguyễn Công Hồng Phong.
- **Đề tài (Đề 7):** *Thiết kế và mô phỏng cánh tay robot 4 bậc tự do phân loại hoa quả ứng dụng trí tuệ nhân tạo.*
- **Yêu cầu cốt lõi của Đề 7:**
  - Phát hiện & phân loại 3–4+ nhóm vật thể đặt tách rời trên bàn (nhóm chọn **5 loại hoa quả**: cam, lê, xoài, táo, thanh long).
  - Xác định vị trí gắp (camera RGB-D cố định nhìn từ trên xuống, hiệu chuẩn tọa độ Pinhole + TF2).
  - Chu trình gắp – đặt bằng cánh tay robot + tay gắp vào các khay tương ứng.
  - Dùng mô hình AI nhỏ (`YOLOv8n`) với dữ liệu ảnh mô phỏng, giới hạn vật thể chiều cao gần nhau, gắp từ trên xuống.
  - **Đối chứng với phương pháp phân loại cổ điển theo màu sắc (HSV) và hình dạng (OpenCV).**
- **GitHub repo:** https://github.com/lehuuquyettop1/fruit-sorting-robot-4dof-doan

## 2. Nguyên tắc & phạm vi ĐÃ CHỐT (rất quan trọng — không thêm lại phần đã bỏ!)
- **Đúng tầm đồ án môn học sinh viên:**
  - **ĐÃ BỎ hoàn toàn:** mô hình ma sát Coulomb, nón ma sát, bộ điều khiển lực kẹp PD (`effort`), thuật toán khớp mặt cầu bình phương tối thiểu phi tuyến / Gauss–Newton, và công thức đổi trục `tool0`–DH `(3.6), (3.7)` cũ.
  - **Điều khiển kẹp hiện tại:** tay gắp song song 2 ngón dùng giao diện **vị trí (`position`)** chuẩn của `ros2_control` (`config/sorting_controllers.yaml`, dung sai mở kẹp `0.004 m` trong `scripts/sorting_auto.py`).
  - **Định vị 3D RGB-D hiện tại (`scripts/rgbd_localization.py`):** Chiếu ngược Pinhole + `TF2` (`fruit_camera_optical` → `base_link`) → lọc bỏ điểm mặt bàn (`Z > 107 mm`) → lấy trung vị (`median`) cụm điểm chỏm đỉnh cao nhất làm `(Cx, Cy)` → lấy `Cz = TABLE_Z (100 mm) + r` theo bán kính danh định từng loại quả (riêng xoài tính thêm góc `yaw` bằng `atan2`).
  - **Thuộc tính vật lý & động học bất biến:** `d1 = 150 mm; L2 = 250 mm; L3 = 220 mm; L4 = 120 mm`, giới hạn khớp `J1: ±180°, J2: ±90°, J3: ±135°, J4: ±180°`, độ mở kẹp tối đa `100 mm`, khối lượng tổng `4,33 kg`.

## 3. Các nâng cấp kỹ thuật & trực quan đã hoàn thành
1. **Robot 4-DOF kiểu cobot công nghiệp:** Nâng cấp visual trong `src/fruit_robot_description/urdf/fruit_robot.urdf` (trắng ngọc trai, xám gunmetal, xanh cobalt, vòng LED cyan, 8 bu-lông đế) — giữ nguyên 100% `<inertial>`, `<collision>`, `<joint>`, `1000/1000` pass `test_kinematics.py`.
2. **5 loại hoa quả 3D tạo hình theo quả thật:** `src/fruit_robot_gazebo_v1/visuals/fruit/` (thanh long 18 tai, táo 5 múi, xoài dáng cong, lê cổ chai, cam vỏ sần) — giữ nguyên 100% `<collision>` và được `yolov8n_v26.pt` nhận diện 5/5 với độ tin cậy `0.89–0.97`.
3. **Khu vực làm việc công nghiệp (`worlds/fruit_sorting.sdf` + `visuals/workcell/`):** Bàn vân gỗ khung nhôm T-slot, 5 thùng phân loại công nghiệp có màu nhận diện, khung treo camera RealSense D435i, sàn epoxy, vạch an toàn vàng–đen, 4 cọc góc và tủ điều khiển HMI + đèn tháp Andon.
4. **Thực nghiệm đối chứng YOLOv8n vs. Màu sắc HSV + Hình dạng (`compare_yolo_vs_hsv.py`):**
   - Chạy trên cùng **225 ảnh tập Test (`717` quả)** (`experiments/hsv_vs_yolo_benchmark.json`, `figures/fig4_so_sanh_yolo_hsv.png`):
   - **YOLOv8n (AI):** `Precision = 100,00%`, `Recall = 100,00%`, `F1 = 100,00%` (`0` bỏ sót, `0` báo giả; `6,13 ms/ảnh`).
   - **HSV + Hình dạng (Cổ điển – OpenCV):** `Precision = 98,00%`, `Recall = 95,54%`, `F1 = 96,75%` (`32` bỏ sót, `14` báo lỗi khi quả gần nhau dính contour / bóng đổ; `0,91 ms/ảnh`).

## 4. Tình trạng Báo cáo Word/PDF & Phiếu giao (trong thư mục `docs/`)
- **Báo cáo chính (bản người dùng đang dùng):**
  - `docs/Bao_Cao_Do_An_Mon_Hoc_Robot_4DOF_da_chinh_sua.docx` & `.pdf`
  - **Định dạng đã chốt:**
    - Nội dung thường: kiểu **`Normal`**, **căn đều 2 bên (`Justify`)**, `Times New Roman` 13 pt; công thức không in đậm, căn giữa.
    - Tiêu đề (giữ nguyên để người dùng tự đánh số tự động trên Word): **`Heading 1` màu Đỏ (`#C00000`)**, **`Heading 2` màu Xanh dương (`#0070C0`)**, **`Heading 3` màu Xanh lá (`#008000`)**.
  - **Các hình ảnh đã cập nhật mới:**
    - `Hình 3.1` (`figures/fig_3_1_mo_hinh_tong_the.png`): Toàn cảnh 3D cobot + 5 quả + workcell mới.
    - `Hình 3.5` (`figures/fig_3_5_nam_loai_hoa_qua.png`): 2 góc nhìn 5 quả mới.
    - `Hình 3.9` (`figures/fig_3_9_dieu_khien_ros2.png`): Sơ đồ điều khiển `Position interface` (đã xóa chữ `Effort/PD`).
    - `Hình 3.14` (`figures/fig_3_14_kien_truc_ros2.png`): Sơ đồ kiến trúc ROS 2 (đã xóa chữ `Gauss–Newton`).
    - `Hình 4.3` (`figures/fig_4_3_yolov8_results_raw.png`): File `results.png` 2×5 gốc do Ultralytics YOLOv8 tự xuất.
    - `Hình 4.5` (`figures/fig4_so_sanh_yolo_hsv.png`): Biểu đồ đối chứng YOLOv8n vs. HSV + Hình dạng.
    - `Hình 4.6` (`figures/fig_4_6_chu_trinh_4_pha.png`): Chuỗi 4 pha gắp–thả thật chụp trên Gazebo Fortress mới.
  - **Bố cục đã chuẩn hóa theo mạch logic mẫu `b1.docx`:** Có `Các vấn đề đặt ra` (Ch1), `2.3.1 Lý do lựa chọn mô hình nhận diện` (Ch2), đoạn hàm mất mát YOLOv8 (`2.3.2`), bỏ `3.1.1` và `(3.6)–(3.7)` (bảng Ch3 liên tục `3.1–3.20`, công thức `3.1–3.21`), bỏ cột `RMSE bề mặt TB` ở `Bảng 4.6`, có mục `TÀI LIỆU THAM KHẢO` trước `PHỤ LỤC A`.
- **Phiếu giao đồ án:** `docs/Phiếu giao ĐA môn học RB và TTNT.docx` & `.pdf` (đã điền đúng các mục chữ đỏ theo mẫu, chuyển sang chữ đen, khớp 100% thông số báo cáo).

## 5. Phong cách trao đổi với người dùng
- Luôn trả lời **tiếng Việt ngắn gọn, rõ ràng, dễ hiểu**, đúng tầm sinh viên đồ án môn học; gắn link `file://` cho các tệp nhắc tới.
- Chỉ thay đổi báo cáo trên đúng tệp người dùng đang dùng (`Bao_Cao_Do_An_Mon_Hoc_Robot_4DOF_da_chinh_sua.docx`), giữ nguyên các tiêu đề người dùng tự chỉnh.
