first terminal:
    conda activate temp3
    cd /mnt/home/Documents/Geomagic_Touch_ROS_Drivers-hydro-devel
    sudo chmod 777 /dev/ttyACM0
    source install/setup.bash && ros2 launch omni_common omni_state.launch.py

second terminal:
    conda activate temp3
    sudo chmod 666 /dev/ttyACM0    (may need modify)
    python teleop_unified.py or LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 python teleop_unified.py

