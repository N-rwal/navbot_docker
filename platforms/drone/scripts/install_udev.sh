#!/usr/bin/env bash
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# scripts/udev/lidar.rules is the single source of truth for the lidar symlink.
# Remove the legacy name that the old LD06 driver used to ship, otherwise
# /dev/ldlidar and /dev/mylidar can both exist and the wrong one gets used.
sudo rm -f /etc/udev/rules.d/ldlidar.rules

sudo cp "$here/udev/lidar.rules" /etc/udev/rules.d/lidar.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "Installed. Expected symlink: /dev/mylidar (RPLIDAR S3)."
echo "Note: the old in-repo LD06 driver (platforms/drone/ros/src/ld06/ldlidar.rules -> /dev/ldlidar)"
echo "is upstream and intentionally not installed; it is disabled in the drone image."
