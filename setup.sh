#!/bin/bash
# Setup script for Haptic Teleoperation System
# This script automates the installation of dependencies

set -e  # Exit on error

echo "=========================================="
echo "Haptic Teleoperation System Setup"
echo "=========================================="
echo ""

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Function to print colored output
print_success() {
    echo -e "${GREEN}✓ $1${NC}"
}

print_error() {
    echo -e "${RED}✗ $1${NC}"
}

print_info() {
    echo -e "${YELLOW}→ $1${NC}"
}

# Check if conda is installed
if ! command -v conda &> /dev/null; then
    print_error "Conda is not installed. Please install Anaconda or Miniconda first."
    echo "Download from: https://docs.conda.io/en/latest/miniconda.html"
    exit 1
fi
print_success "Conda found"

# Check if ROS2 is installed
if [ -f "/opt/ros/humble/setup.bash" ]; then
    print_success "ROS2 Humble found"
    ROS_DISTRO="humble"
elif [ -f "/opt/ros/foxy/setup.bash" ]; then
    print_success "ROS2 Foxy found"
    ROS_DISTRO="foxy"
else
    print_error "ROS2 not found. Please install ROS2 first."
    echo "Installation guide: https://docs.ros.org/en/humble/Installation.html"
    exit 1
fi

# Get the directory where this script is located
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
cd "$SCRIPT_DIR"

echo ""
print_info "Creating conda environment 'haptic_teleop'..."

# Check if environment already exists
if conda env list | grep -q "^haptic_teleop "; then
    echo ""
    read -p "Environment 'haptic_teleop' already exists. Remove and recreate? (y/n) " -n 1 -r
    echo ""
    if [[ $REPLY =~ ^[Yy]$ ]]; then
        print_info "Removing existing environment..."
        conda env remove -n haptic_teleop -y
    else
        print_info "Skipping environment creation"
        exit 0
    fi
fi

# Create conda environment
print_info "Creating new conda environment..."
conda create -n haptic_teleop python=3.10 -y

print_success "Conda environment created"

# Activate environment
print_info "Activating environment..."
source "$(conda info --base)/etc/profile.d/conda.sh"
conda activate haptic_teleop

# Install Python dependencies
echo ""
print_info "Installing Python dependencies..."
pip install -r requirements.txt

print_success "Python dependencies installed"

# Install ROS2 Python packages
echo ""
print_info "Installing ROS2 Python packages..."
pip install rclpy sensor-msgs || {
    print_error "Failed to install ROS2 packages via pip"
    echo "You may need to install them via apt:"
    echo "  sudo apt install ros-${ROS_DISTRO}-rclpy ros-${ROS_DISTRO}-sensor-msgs"
}

# Check for RealSense SDK
echo ""
print_info "Checking for RealSense SDK..."
if command -v realsense-viewer &> /dev/null; then
    print_success "RealSense SDK found"
else
    print_error "RealSense SDK not found"
    echo ""
    echo "To install RealSense SDK, run:"
    echo "  sudo apt-key adv --keyserver keyserver.ubuntu.com --recv-key F6E65AC044F831AC80A06380C8B3A55A6F3EFCDE"
    echo "  sudo add-apt-repository \"deb https://librealsense.intel.com/Debian/apt-repo \$(lsb_release -cs) main\" -u"
    echo "  sudo apt install librealsense2-dkms librealsense2-utils librealsense2-dev"
fi

# Verify installation
echo ""
print_info "Verifying installation..."
python -c "import numpy; print('  numpy:', numpy.__version__)" || print_error "numpy not found"
python -c "import cv2; print('  opencv:', cv2.__version__)" || print_error "opencv not found"
python -c "import pyrealsense2 as rs; print('  pyrealsense2:', rs.__version__)" || print_error "pyrealsense2 not found"
python -c "import PIL; print('  Pillow:', PIL.__version__)" || print_error "Pillow not found"

echo ""
echo "=========================================="
print_success "Setup complete!"
echo "=========================================="
echo ""
echo "To activate the environment, run:"
echo "  conda activate haptic_teleop"
echo ""
echo "To run the teleoperation system:"
echo "  1. Terminal 1: Start haptic device driver"
echo "     cd Geomagic_Touch_ROS_Drivers-hydro-devel"
echo "     source install/setup.bash && ros2 launch omni_common omni_state.launch.py"
echo ""
echo "  2. Terminal 2: Start teleoperation"
echo "     conda activate haptic_teleop"
echo "     python teleop_unified.py --cameras 2"
echo ""
echo "For more information, see README_haptic.md"
echo ""
