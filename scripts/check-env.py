"""Offline smoke check: imports/ROS message conversion only, no devices opened."""
import importlib
import sys
from pathlib import Path
root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))
assert sys.prefix == str(root / ".venv"), sys.prefix
assert sys.version_info[:2] == (3, 12), sys.version
for module in ("numpy", "cv2", "PIL", "serial", "minimalmodbus", "rclpy",
               "sensor_msgs.msg", "pyrealsense2", "pyorbbecsdk", "UR_Robot",
               "real.camera_adapters", "real.robotiq_modbus", "teleop_unified"):
    imported = importlib.import_module(module)
    print(f"OK {module}: {getattr(imported, '__file__', 'built-in')}")
from omni_msgs.msg import OmniState
from rclpy.serialization import serialize_message, deserialize_message
message = deserialize_message(serialize_message(OmniState()), OmniState)
print("OK Jazzy omni_msgs native typesupport serialization")
print("Environment verified; no robot commands sent.")
