#!/usr/bin/env bash

# Read-only checks for the verified Taishan Pi ROS 1 deployment environment.
set -u

failures=0
warnings=0

pass() { printf '[PASS] %s\n' "$*"; }
warn() { printf '[WARN] %s\n' "$*"; warnings=$((warnings + 1)); }
fail() { printf '[FAIL] %s\n' "$*"; failures=$((failures + 1)); }

printf 'C1 lidar deployment preflight\n'
printf 'user=%s arch=%s kernel=%s\n' "$(id -un)" "$(uname -m)" "$(uname -r)"

if [ "$(uname -m)" = "aarch64" ]; then
  pass 'architecture is aarch64'
else
  fail "expected aarch64, found $(uname -m)"
fi

if [ -r /etc/os-release ] && grep -q 'VERSION_ID="20.04"' /etc/os-release; then
  pass 'Ubuntu version is 20.04'
else
  fail 'Ubuntu 20.04 was not detected'
fi

if [ -f /opt/ros/noetic/setup.bash ]; then
  pass 'ROS Noetic setup exists'
else
  fail '/opt/ros/noetic/setup.bash is missing'
fi

if command -v catkin_make >/dev/null 2>&1; then
  pass 'catkin_make is available'
else
  fail 'catkin_make is not available'
fi

if id -nG | tr ' ' '\n' | grep -qx dialout; then
  pass "$(id -un) belongs to dialout"
else
  fail "$(id -un) does not belong to dialout"
fi

if [ -e /dev/ttyS3 ]; then
  pass '/dev/ttyS3 exists'
  if [ -r /dev/ttyS3 ] && [ -w /dev/ttyS3 ]; then
    pass '/dev/ttyS3 is readable and writable'
  else
    fail '/dev/ttyS3 is not readable and writable by the current user'
  fi
else
  fail '/dev/ttyS3 is missing'
fi

serial_devices=0
for device in /dev/serial/by-id/*; do
  [ -e "$device" ] || continue
  printf '[INFO] serial device: %s -> %s\n' "$device" "$(readlink -f "$device")"
  serial_devices=$((serial_devices + 1))
done
if [ "$serial_devices" -eq 0 ]; then
  fail 'no /dev/serial/by-id device found; check C1 USB connection'
else
  pass "found $serial_devices stable serial device(s)"
fi

for service in \
  mavros.service \
  imgsave_yolo.service \
  ros_coordinate.service \
  ros_yolorknn.service \
  yolo_camera.service; do
  if systemctl is-active --quiet "$service" 2>/dev/null; then
    warn "$service is active and may conflict with this chain"
  fi
done

if command -v fuser >/dev/null 2>&1; then
  owners="$(fuser /dev/ttyS3 2>/dev/null || true)"
  if [ -n "$owners" ]; then
    warn "/dev/ttyS3 is currently in use by PID(s):$owners"
  else
    pass '/dev/ttyS3 is not currently occupied'
  fi
fi

printf 'Summary: %d failure(s), %d warning(s)\n' "$failures" "$warnings"
if [ "$failures" -ne 0 ]; then
  exit 1
fi
