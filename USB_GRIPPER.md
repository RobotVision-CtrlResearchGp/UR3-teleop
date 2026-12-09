# USB Robotiq Gripper

The Geomagic launch command is unchanged. Only the second terminal's
`teleop_unified.py` selects the gripper transport. No VLMasAM import is required.

Use the local project environment (dependencies are installed):

```bash
cd /home/jj/projects/UR3-teleop
source scripts/activate-jj.sh
python -m pip install minimalmodbus==2.1.1 pyserial==3.5
```

Add these arguments to the existing teleoperation command:

```bash
--gripper-backend usb_modbus \
--gripper-serial-port /dev/serial/by-id/usb-FTDI_FT232R_USB_UART_AB0MLQCE-if00-port0 \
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
read/write timeout is 0.05 seconds. Blocking grasp helpers have a 15-second motion
timeout. Shutdown attempts to stop USB finger motion and releases the connection.

Saved gripper values remain actual raw encoder positions (0-255, increasing toward
closed), not normalized opening fractions or commanded targets. The open/closed
arguments clip USB command endpoints; they do not rescale recorded feedback.
The 3/227 endpoints were observed in the current gripper full-stroke trial on 2026-11-24.

For current data collection, run `bash scripts/teach-jj.sh`. It selects USB,
records one RealSense RGB-D stream, starts paused, and reads USB status every
0.1 seconds even while paused. Unrecovered status or command errors pause control without
replaying motion; communication recovery requires an explicit operator restart.
Pausing attempts arm and USB gripper stops independently. No reset/activation is
sent. Preserve continuous communication during waits: fault 0x09 reports a
communication gap of at least one second.

Status reads reject every invalid CRC. A CRC failure permits one additional FC03
read, with a 0.20-second total read budget; non-CRC errors and gripper faults are
not retried. No activation, move or stop write is automatically repeated.
The observed healthy baseline was 607/607 reads, maximum round trip 0.019 s;
0.05-second I/O timeouts and the 0.20-second read budget stay below the existing
0.30-second guarded input freshness check. Freshness is checked again after USB
and camera work, before a servo command can be sent. These are engineering
budgets, not a measured physical stop guarantee.

Counters for CRC frames, successful read recoveries and failed reads are exposed
in ROS feedback under `link`. A recovered read is not reported as a clean physical
link. Persistent CRC failures still pause control. RealSense streaming plus an
independent read-only serial loop reproduced one CRC error and one Linux UART
framing error in 596 reads; the physical/USB-driver cause is not yet identified.
The USB Hub topology alone did not justify blaming the user's rear connector.

Offline checks (no hardware):

```bash
python -B scripts/check-usb-gripper-recovery.py
python -B scripts/check-guarded-teach.py
python -B scripts/check-data-paths.py
```
