#!/usr/bin/env bash
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# scripts/udev/lidar.rules is the single source of truth for the lidar symlink.
# Remove the legacy name that the upstream ld06 driver used to ship, otherwise
# /dev/ldlidar and /dev/mylidar can both exist and the wrong one gets used.
sudo rm -f /etc/udev/rules.d/ldlidar.rules

sudo cp "$here/udev/lidar.rules" /etc/udev/rules.d/lidar.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "Installed. Expected symlink: /dev/mylidar (LD06/LD19)."
echo "Note: the in-repo driver copy (platforms/drone/ros/src/ld06/ldlidar.rules -> /dev/ldlidar) is"
echo "upstream and intentionally not installed; use /dev/mylidar."
