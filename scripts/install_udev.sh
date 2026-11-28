#!/usr/bin/env bash
# Install stable udev symlinks for the LD06 lidar and Yahboom IMU.
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
sudo cp "$here/udev/lidar.rules" /etc/udev/rules.d/lidar.rules
sudo cp "$here/udev/myimu.rules" /etc/udev/rules.d/myimu.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "Installed. Expected symlinks: /dev/mylidar (LD06), /dev/myimu (Yahboom IMU)"
