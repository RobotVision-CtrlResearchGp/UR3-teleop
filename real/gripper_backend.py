"""Selectable UR-controller socket or independent USB Robotiq connection."""


def connect_gripper(backend, robot_ip, serial_port=None, slave_id=9,
                    baudrate=115200, open_position=0, closed_position=255,
                    activate=False, allow_inactive=False):
    if backend == 'native':
        from real.robotiq_gripper import RobotiqGripper
        gripper = RobotiqGripper()
    elif backend == 'usb_modbus':
        from real.robotiq_modbus import RobotiqModbusGripper
        gripper = RobotiqModbusGripper(serial_port, slave_id=slave_id, baudrate=baudrate,
                                      open_position=open_position, closed_position=closed_position)
    else:
        raise ValueError(f'Unknown gripper backend: {backend}')
    try:
        if backend == 'native':
            gripper.connect(robot_ip, 63352)
        else:
            gripper.connect()
        if activate:
            gripper.activate()
        if not gripper.is_active() and not allow_inactive:
            raise RuntimeError('Gripper not ready. Inspect it before using --activate-gripper; '
                               'activation may move the fingers.')
        return gripper
    except BaseException:
        gripper.disconnect()
        raise
