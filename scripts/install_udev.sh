#!/usr/bin/env bash
# Install stable udev symlinks for the LD06 lidar, Yahboom IMU and arm FT232H.
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
sudo cp "$here/udev/lidar.rules" /etc/udev/rules.d/lidar.rules
sudo cp "$here/udev/myimu.rules" /etc/udev/rules.d/myimu.rules
sudo cp "$here/udev/openmanipulator.rules" /etc/udev/rules.d/openmanipulator.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "Installed. Expected symlinks: /dev/mylidar (LD06), /dev/myimu (Yahboom IMU), /dev/openmanipulator (FT232H arm)"
