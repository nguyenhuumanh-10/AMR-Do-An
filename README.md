# AMR Đồ án

Robot kho hàng dùng Orange Pi 4 Pro chạy ROS 2 Humble, ESP32 điều khiển bánh xe và bàn nâng, và app Windows kết nối qua Bluetooth SPP. Orange Pi điều phối khảo sát, nhận diện pallet, điều hướng Nav2 và xếp hàng vào kho.

| Thư mục | Nội dung |
| --- | --- |
| [windows-app](windows-app/) | Mã Python/PySide6 của app, launcher và kiểm thử |
| [orange-pi/amr_ws](orange-pi/amr_ws/) | Các gói ROS 2 đang dùng và model nhận diện |
| [orange-pi/amr_bt](orange-pi/amr_bt/) | Gateway Bluetooth SPP đang dùng |
| [orange-pi/deploy](orange-pi/deploy/) | Script khởi động, bộ giám sát và hai mẫu dịch vụ systemd |
| [esp32](esp32/) | Firmware `esp-nav2-final` và sketch thử cơ cấu `testnangha` |
| [hardware](hardware/) | Mô hình SolidWorks và sơ đồ dây Fritzing |
| [docs](docs/) | Slide bảo vệ, báo cáo, sơ đồ hệ thống và bản vẽ Draw.io |

## App Windows

Cài Python 3.12 x64 và mở PowerShell từ thư mục repo. Chọn cổng COM **Outgoing** của Orange Pi trong Bluetooth Settings.

```powershell
Set-Location windows-app
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m amr_control_center --robot --port COM6
```

Thay `COM6` bằng cổng thực tế. Chế độ demo chạy bằng `.\.venv\Scripts\python.exe -m amr_control_center`. Chạy kiểm thử từ `windows-app` bằng `.\.venv\Scripts\python.exe -m unittest discover -s tests`.

Đóng gói EXE trong `windows-app` khi cần phát hành.

```powershell
.\.venv\Scripts\python.exe -m pip install pyinstaller==6.20.0
.\.venv\Scripts\python.exe -m PyInstaller --noconfirm --onedir --windowed --name "AMR Đồ án" --hidden-import serial.serialwin32 --hidden-import serial.tools.list_ports_windows run_robot.py
```

## Orange Pi 4 Pro

Các mẫu triển khai dùng Ubuntu 22.04, ROS 2 Humble và tài khoản `orangepi`. `orange-pi/amr_ws` tương ứng với `~/amr_ws`, còn `orange-pi/amr_bt` tương ứng với `~/amr_bt`. Dùng hai workspace trống trên máy cài mới. Từ thư mục repo, sao chép mã và model rồi build sau khi cài `rosdep` và `colcon`.

```bash
mkdir -p ~/amr_ws/src ~/amr_ws/models ~/amr_bt/src
cp -a orange-pi/amr_ws/src/. ~/amr_ws/src/
cp -a orange-pi/amr_ws/models/. ~/amr_ws/models/
cp -a orange-pi/amr_bt/src/. ~/amr_bt/src/
source /opt/ros/humble/setup.bash
rosdep install --from-paths ~/amr_ws/src ~/amr_bt/src --ignore-src -r -y
(cd ~/amr_ws && colcon build --symlink-install)
(cd ~/amr_bt && colcon build --symlink-install)
```

Camera cần runtime NPU tương thích của hệ điều hành. Cấu hình `robot_vision` và script khởi động cần `/opt/vpm_run/vpm_run` cùng `~/amr_ws/models/amr_best_6_pcq_a733.nb`. Repo có model `.nb` và `best.onnx`. Cài runtime NPU từ bộ phần mềm của Orange Pi.

Khi thiết lập autostart, chép `orange-pi/deploy/amr_boot.sh` thành `~/amr_boot.sh` và ba file trong `deploy/supervisor/` vào `~/.local/lib/amr-do-an/`. Hai file `deploy/systemd/*.example` là mẫu cho `amr.service` và `amr-bluetooth-gateway.service`. Config gateway dùng RFCOMM kênh 22. Điền địa chỉ Bluetooth của máy Windows được phép điều khiển trong cấu hình cục bộ của Pi, tại biến `AMR_CONTROL_BT_ADDRESS`.

Kiểm tra đường dẫn USB, camera, model và cấu hình vùng chạy trước khi bật autostart. Với cấu hình hiện có, nếu app xác nhận kết nối trong 60 giây, robot chờ START từ app. Sau 60 giây không có app, bộ giám sát dùng nhánh tự động khi hệ thống đủ điều kiện.

## ESP32

Mở [esp-nav2-final.ino](esp32/esp-nav2-final/esp-nav2-final.ino) trong Arduino IDE và chọn **ESP32 Dev Module**. Phiên bản Arduino-ESP32 đã dùng là **3.3.12**. Bản này giữ lệnh thêm 50 ms từ lần đầu công tắc MIN hoặc MAX tác động, sau đó tắt driver và báo ngay kết quả cho Pi.

[testnangha.ino](esp32/testnangha/testnangha.ino) là sketch thử riêng. Dùng Serial Monitor 115200 baud với các lệnh `UP MAX`, `DOWN MAX`, `DOWN EXTRA`, `STATUS` và `STOP`. `DOWN EXTRA` dành cho bộ xy lanh đã xác nhận có cơ chế tự ngắt cuối hành trình bên trong.

Giữ nguyên các thông báo giấy phép trong những gói thư viện đi kèm. Báo cáo và slide trong `docs/` có thông tin tác giả của đồ án.
