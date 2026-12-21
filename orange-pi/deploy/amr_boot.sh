
#!/bin/bash

export HOME=/home/orangepi
export ROS_LOCALHOST_ONLY=1
export PYTHONUNBUFFERED=1

source /opt/ros/humble/setup.bash || exit 1
source /home/orangepi/amr_ws/install/setup.bash || exit 1

cd /home/orangepi/amr_ws || exit 1

ESP32="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
LIDAR="/dev/serial/by-id/usb-Prolific_Technology_Inc._USB-Serial_Controller-if00-port0"
CAMERA="/dev/video0"
MODEL="/home/orangepi/amr_ws/models/amr_best_6_pcq_a733.nb"

echo "[AMR BOOT] Checking hardware connections..."

while true; do
    READY=1

    if [[ ! -c "$ESP32" || ! -r "$ESP32" || ! -w "$ESP32" ]]; then
        echo "[WAIT] ESP32"
        READY=0
    fi

    if [[ ! -c "$LIDAR" || ! -r "$LIDAR" || ! -w "$LIDAR" ]]; then
        echo "[WAIT] LD14 LiDAR"
        READY=0
    fi

    if [[ ! -c "$CAMERA" || ! -r "$CAMERA" || ! -w "$CAMERA" ]]; then
        echo "[WAIT] Camera"
        READY=0
    fi

    if [[ ! -r "$MODEL" ]]; then
        echo "[WAIT] YOLO model"
        READY=0
    fi

    if [[ "$READY" == "1" ]]; then
        break
    fi

    sleep 5
done

echo "[OK] ESP32 connected"
echo "[OK] LD14 connected"
echo "[OK] Camera connected"
echo "[OK] YOLO model available"

echo "[AMR BOOT] Starting full AMR system..."
exec /usr/bin/python3 /home/orangepi/.local/lib/amr-do-an/amr_session_supervisor.py --app-supervision true --app-wait-timeout 60
