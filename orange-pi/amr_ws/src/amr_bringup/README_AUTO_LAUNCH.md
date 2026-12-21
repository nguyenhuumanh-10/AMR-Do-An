# AMR — Khởi động tổng, tự START ngoại tuyến, khôi phục toàn phiên

## Chạy
Dừng trước tất cả launch AMR đang chạy thủ công. Đặt robot tại HOME vật lý, kho A/B trống, bàn nâng không chở pallet. Đây là điều kiện thực tế của chế độ demo EMPTY hiện có trong Task Manager, không phải cảm biến xác minh tải.

```bash
cd ~/amr_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select amr_bringup robot_slam
source install/setup.bash
ros2 launch amr_bringup amr_system_auto.launch.py
```

- `auto_start:=true` mặc định, không cần SSH/Wi-Fi để gọi START. `auto_start:=false` khởi động các node nhưng chờ lệnh tay.
- 8 launch gốc theo thứ tự model, bridge, LD14, IEKF, SLAM, Nav2 (gồm OpenNav và Scan Guard), vision, task.
- ProcessStarted kích hoạt bước kế tiếp; timeout khởi động 12 giây mỗi stage như trước. Sau stage cuối, node `amr_auto_start` đợi đủ 20 tên node ROS gốc (kể cả các node Nav2/OpenNav và velocity mux), cùng service `/robot_task/start`. Nếu thiếu node/service sau 60 giây, helper thoát để supervisor khôi phục toàn phiên.
- Không đợi map/TF, IMU data, BASE hoặc lifecycle ACTIVE trước START: START khởi tạo ESP32 và hạ bàn nâng; các kiểm tra readiness thực tế vẫn do Task Manager và bộ điều khiển gốc sở hữu. Phát hiện node trên graph không đồng nghĩa mọi node đã ACTIVE hoặc sensor tốt.
- Gọi Trigger `/robot_task/start` một lần. Log `AUTO_START_SEND`, `AUTO_START_ACCEPTED` hoặc `AUTO_START_REJECTED`/`AUTO_START_REPLY_UNKNOWN`. Helper ở lại sau phản hồi, không tự tạo nhiệm vụ mới.
- Claim START được ghi nguyên tử trước khi gửi, giữ qua các lần khởi động lại child launch trong cùng supervisor. Lỗi trước claim -> tự khôi phục rồi thử START; lỗi sau claim -> vẫn tự khôi phục toàn bộ launch, không tự gửi START lần hai. Nếu không rõ service đã nhận hay chưa cũng không thử lại. Cần đưa robot về HOME thật và chuẩn bị lại hàng/kho trước khi khởi động supervisor mới.
- Node thoát bất ngờ (kể cả mã 0), lỗi tạo tiến trình, hoặc lỗi launch dẫn đến dừng phiên. Supervisor dọn nhóm tiến trình thuộc phiên, chờ 3 giây, chạy lại toàn bộ. Không dùng pkill toàn hệ thống. SLAM không respawn riêng trong launch tổng.
- Ctrl+C dừng supervisor và phiên hiện tại, không tự khởi động lại. Không reboot Orange Pi/ESP32. Không thay đổi tốc độ/thuật toán robot hoặc tự xóa kho vật lý.
- Không nhận dạng mọi WARN/ERROR, FAULT nghiệp vụ hay node còn sống nhưng treo sau startup. Không tự khởi động lại nhiệm vụ sau COMPLETE. Chưa tích hợp tự chạy khi cấp nguồn.
- `restart_delay_s:=5.0` thay đổi thời gian chờ reset. Không chạy song song launch thủ công với launch tổng (lock chỉ ngăn hai supervisor cùng tài khoản).
- Nếu muốn chạy sau khi mất SSH, dùng `nohup ros2 launch amr_bringup amr_system_auto.launch.py > ~/amr_auto.log 2>&1 < /dev/null &` sau khi source ROS/workspace; lưu `$!` để dừng bằng SIGINT. Không dùng script offline cũ trỏ tới `amr_system_ordered.launch.py` nếu muốn tự START.

## Kiểm thử
Python syntax; 5 bài kiểm thử graph contract và atomic claim; 3 bài kiểm thử supervisor (4 trường hợp tính cả subtest). Chưa chạy ROS 2 Humble/Orange Pi thực tế, chưa kiểm chứng DDS/lifecycle bằng robot thật.

```bash
python3 ~/amr_ws/src/amr_bringup/test/test_auto_start.py
python3 ~/amr_ws/src/amr_bringup/test/test_session_supervisor.py
```
