# USB Robotiq Gripper

The Geomagic launch command is unchanged. Only the second terminal's
`teleop_unified.py` selects the gripper transport. No VLMasAM import is required.

Install into the environment used for teleoperation:

```bash
conda activate haptic_teleop
python -m pip install minimalmodbus==2.1.1 pyserial==3.5
```

Add these arguments to the existing teleoperation command:

```bash
--gripper-backend usb_modbus \
--gripper-serial-port /dev/serial/by-id/usb-FTDI_USB_TO_RS-485_DA61JBAY-if00-port0 \
--gripper-open-position 3 --gripper-closed-position 227 \
--gripper-speed 30 --gripper-force 20
```

`--gripper-backend native` (the default) uses the UR controller's TCP port 63352.
`--gripper-slave-id` defaults to 9 and `--gripper-baudrate` to 115200, 8N1.
The USB port is opened exclusively; close other gripper programs first.

Connections do not reset or activate the gripper in either backend. If it is not
ready, startup fails before the home move. After checking the hardware, use
`--activate-gripper` to explicitly allow activation, which can move the fingers.
An already-ready gripper is not reactivated. Commands are not automatically retried.

The existing startup/episode-reset behavior still moves the arm home and opens
the gripper. Changing the connection does not make this a read-only program.
Speed/force now default to conservative raw values 30/20 in both modes; the
previous teleop values can be requested explicitly with `--gripper-speed 200
--gripper-force 50`.

Both `--gripper-control-mode binary` and `continuous` remain available. `move()`
waits only for serial communication, not completion of finger travel. Each serial
read/write timeout is 0.5 seconds. Blocking grasp helpers have a 15-second motion
timeout. Shutdown attempts to stop USB finger motion and releases the connection.

Saved gripper values remain actual raw encoder positions (0-255, increasing toward
closed), not normalized opening fractions or commanded targets. The open/closed
arguments clip USB command endpoints; they do not rescale recorded feedback.
The 3/227 endpoints are specific to the previously tested gripper.

Offline checks (no hardware):

```bash
python -B -m unittest discover -s tests -p 'test_usb_gripper.py' -v
```
