#!/usr/bin/env bash
# Install a stable udev symlink for the RPLIDAR S3.
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
sudo cp "$here/udev/lidar.rules" /etc/udev/rules.d/lidar.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "Installed. Expected symlink: /dev/mylidar (RPLIDAR S3)"
