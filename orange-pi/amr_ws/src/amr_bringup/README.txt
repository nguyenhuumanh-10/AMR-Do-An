AMR BRINGUP - package ROS 2 Humble doc lap

1) Chep amr_bringup_full.zip vao /home/orangepi/
2) Dung moi ros2 launch cu truoc khi mo launch tong
3) Giai nen DUONG DAN (tao ra ~/amr_ws/src/amr_bringup/):
   cd ~/amr_ws
   unzip -o ~/amr_bringup_full.zip -d ~/amr_ws/src/
4) Build:
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install --packages-select amr_bringup
   source install/setup.bash
5) Kiem tra file da cai:
   ros2 pkg prefix amr_bringup
   ls $(ros2 pkg prefix amr_bringup)/share/amr_bringup/launch/
6) Chay:
   export ROS_LOCALHOST_ONLY=1
   ros2 daemon stop
   ros2 launch amr_bringup amr_system_ordered.launch.py

Cau truc:
  amr_ws/src/amr_bringup/
    package.xml
    CMakeLists.txt
    launch/amr_system_ordered.launch.py

Launch ke thua cac launch hien co cua robot_model, robot_esp32_nav2_bridge,
robot_slam, robot_iekf, robot_nav, robot_vision, robot_task_manager.
Khong sua source cua chung va khong chay trung ros2 launch.

CHU Y: ten launch con cua tung package trong file launch tong la danh sach
kinh nghiem tu lan truoc, chua xac nhan truc tiep tren Orange Pi. Neu bao
'AMR launch not found', can doi chieu `find ~/amr_ws/src -name '*.launch.py'`
va dieu chinh danh sach STAGES bang file day du.
File tong khong tu sua timestamp driver sai / hardcode TF sai.
