first terminal:
cd Geomagic_Touch_ROS_Drivers-hydro-devel
sudo chmod 777 /dev/ttyACM0
source install/setup.bash && ros2 launch omni_common omni_state.launch.py

second terminal:
conda activate haptic_teleop
sudo chmod 666 /dev/ttyACM0    (may need modify)
python teleop_unified.py \
or 
LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 python teleop_unified.py
or
LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6  python teleop_unified.py --cameras 2 --control-mode servoj --control-rate 10 --servoj-lookahead 0.1 --servoj-gain 300 --command-smoothing 0.4 --save-path /home/yjk/Documents/synthesize_dataset/
or
LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 \
python teleop_unified.py \
--camera realsense:922612070843 \
--camera orbbec:CV28460000FJ \
--gripper-control-mode binary \
--control-mode servoj \
--control-rate 10 \
--servoj-lookahead 0.1 \
--servoj-gain 300 \
--command-smoothing 0.4 \
--save-path /home/yjk/Documents/synthesize_dataset/ \
--activate-gripper
or
LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 \
python teleop_unified.py \
--camera realsense:922612070843 \
--camera orbbec:CV28460000FJ \
--gripper-control-mode binary \
--control-mode servoj \
--control-rate 10 \
--servoj-lookahead 0.1 \
--servoj-gain 300 \
--command-smoothing 0.4 \
--save-path /home/yjk/Documents/synthesize_dataset/
--gripper-backend usb_modbus \
--gripper-serial-port /dev/serial/by-id/usb-FTDI_USB_TO_RS-485_DA61JBAY-if00-port0 \
--gripper-open-position 3 \
--gripper-closed-position 227 \
--gripper-speed 30 \
--gripper-force 20