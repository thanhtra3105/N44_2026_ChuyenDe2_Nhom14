# Hệ Thống Hạ Cánh Chính Xác Cho UAV Bằng ArUco Marker

Dự án xây dựng hệ thống hạ cánh tự động chính xác cho UAV lên marker ArUco (`0,20 m × 0,20 m`) bằng **Raspberry Pi 5** (camera mắt cá **IMX708 1280×720**) và bộ điều khiển bay **STM32** (lọc Kalman 3 trạng thái dung hợp IMU + thị giác và điều khiển PID nối tầng) giao tiếp qua UART.

---

## 1. Cấu trúc thư mục dự án

```text
final/
├── README.md                          # Tài liệu tổng quan dự án
├── Report/
│   └── Nhom14_3 (1).docx              # Báo cáo đồ án cuối kỳ
├── VideoDemo/
│   ├── Demo1.mp4                      # Video demo thực nghiệm 1
│   └── Demo2.mp4                      # Video demo thực nghiệm 2
└── Src/
    ├── calib_images_fisheye/          # Dữ liệu & công cụ hiệu chuẩn camera mắt cá
    │   ├── calib_01.png .. calib_16.png
    │   ├── camera_calibration.npz     # Tham số nội & hệ số méo mắt cá đã hiệu chuẩn
    │   └── capture_chessboard.py      # Web tool chụp bàn cờ & tính thông số hiệu chuẩn
    └── uav_vision/                    # Mã nguồn chính của hệ thống (Pi 5 + STM32)
        ├── main.py                    # Chương trình chính chạy trên Raspberry Pi 5
        ├── vision.py                  # Phát hiện ArUco, khử méo mắt cá, solvePnP & đổi hệ FRD
        ├── camera.py                  # Đọc ảnh từ Pi Camera (Picamera2) hoặc OpenCV/file
        ├── config.py                  # Cấu hình chung (marker, camera, hiệu chuẩn, UART)
        ├── protocol.py                # Đóng gói/giải mã gói UART 30 byte + CRC-16
        ├── selftest.py                # Kiểm thử nhanh giao thức UART & pipeline thị giác
        ├── analyze_logs.py            # Phân tích log CSV sau khi chạy thực nghiệm
        ├── figures/                   # Các biểu đồ kết quả thực nghiệm (fig_4_1 .. fig_4_13)
        └── fc/                        # Code C trên bộ điều khiển bay STM32
            ├── vision_rx.h / .c       # Nhận & kiểm tra CRC-16 gói tin UART từ Pi 5
            └── vision_landing.h / .c  # Bộ lọc Kalman 3 trạng thái & PID nối tầng hạ cánh
```

---

## 2. Giải thích cơ bản các thư mục và file

### `Report/` & `VideoDemo/`
- **`Report/Nhom14_3 (1).docx`**: Báo cáo chi tiết lý thuyết, thiết kế phần mềm (Pi 5 & STM32) và kết quả thực nghiệm.
- **`VideoDemo/Demo1.mp4`, `Demo2.mp4`**: Video quay lại quá trình thử nghiệm hệ thống.

### `Src/calib_images_fisheye/` (Hiệu chuẩn camera)
- **`capture_chessboard.py`**: Mở giao diện web (cổng `5000`) để chụp ảnh bàn cờ `8×6` và chạy hiệu chuẩn camera mắt cá.
- **`calib_01.png` – `calib_16.png`**: 16 ảnh bàn cờ dùng để hiệu chuẩn.
- **`camera_calibration.npz`**: File tham số camera (`camera_matrix`, `dist_coeffs`, `1280×720`) sau hiệu chuẩn.

### `Src/uav_vision/` (Mã nguồn trên Raspberry Pi 5)
- **`main.py`**: Vòng lặp chính trên Pi 5 — lấy ảnh từ `camera.py`, gọi `vision.py` để tìm marker và tọa độ `(x, y, z)`, đóng gói qua `protocol.py` gửi UART xuống STM32 (có tùy chọn `--preview` xem qua web và `--log` lưu CSV).
- **`vision.py`**: Lõi xử lý thị giác — nạp file `.npz`, nhận diện ArUco (`DICT_5X5_250`), khử méo 4 góc mắt cá, giải `SOLVEPNP_IPPE_SQUARE`, lọc sai số và chuyển tọa độ về hệ thân **FRD**.
- **`camera.py`**: Trừu tượng hóa nguồn ảnh (`PiCamera` dùng `picamera2` trên Pi, hoặc `CvCamera` dùng webcam/video để test offline).
- **`config.py`**: Chứa toàn bộ cấu hình (kích thước marker `0.20 m`, độ phân giải `1280×720`, ma trận `CAM_TO_BODY`, cổng UART `/dev/serial0` baud `115200`).
- **`protocol.py`**: Định nghĩa gói tin nhị phân **30 byte** (`0xA5 0x5A`, `flags`, `seq`, `t_ms`, `age_ms`, `x/y/z`, `reproj`, `marker_id`, `CRC-16`).
- **`selftest.py`**: Script kiểm thử nhanh encode/decode UART và pipeline phát hiện ArUco với ảnh giả lập.
- **`analyze_logs.py`**: Đọc file CSV log từ `main.py` để thống kê FPS, tỷ lệ nhận diện, độ lệch chuẩn `(x, y, z)` và độ trễ xử lý.
- **`figures/`**: Thư mục chứa các hình ảnh biểu đồ kết quả của báo cáo.

### `Src/uav_vision/fc/` (Mã nguồn C trên STM32)
- **`vision_rx.h` / `vision_rx.c`**: Nhận từng byte UART từ Pi 5, đồng bộ header `0xA5 0x5A` và kiểm tra `CRC-16`.
- **`vision_landing.h` / `vision_landing.c`**: Dung hợp dữ liệu thị giác với IMU bằng bộ lọc Kalman 3 trạng thái `[pos, vel, bias]` (500 Hz) và chạy PID nối tầng vị trí – vận tốc cho chế độ hạ cánh.

---

## 3. Hướng dẫn chạy cơ bản

> **Lưu ý:** Copy file `Src/calib_images_fisheye/camera_calibration.npz` vào `Src/uav_vision/` (hoặc truyền đường dẫn qua `--calib`).

```bash
cd Src/uav_vision

# 1. Kiểm thử nhanh giao thức & pipeline (đặt camera_calibration.npz vào Src/uav_vision/ hoặc Src/)
python3 selftest.py

# 2. Chạy thử với web preview (chưa cần nối UART STM32)
python3 main.py --calib ../calib_images_fisheye/camera_calibration.npz --no-serial --preview 5000

# 3. Chạy chính thức trên Pi 5 kết nối STM32 qua UART và ghi log
python3 main.py --calib ../calib_images_fisheye/camera_calibration.npz --serial /dev/serial0 --baud 115200 --log run.csv

# 4. Phân tích log sau khi chạy
python3 analyze_logs.py run.csv
```
