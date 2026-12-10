#!/usr/bin/env bash
# Raise kernel UDP socket buffers for CycloneDDS large messages (images, clouds).
# /etc/sysctl.d/60-cyclonedds.conf lives inside this container, so the host
# kernel never reads it; this container is privileged and writes the host kernel
# directly. Idempotent: only raises values that are below target. Sourced from
# ~/.bashrc so it reapplies after a host reboot / container restart.
# See /root/brain/known_issues/raw_1080p_cyclonedds_frame_loss.md (2026-11-16).
_dds_sysctl_raise() {
  local key=$1 target=$2 cur
  cur=$(cat "/proc/sys/${key//.//}" 2>/dev/null) || return 0
  [ "$cur" -lt "$target" ] && sysctl -q -w "$key=$target" 2>/dev/null
  return 0
}
_dds_sysctl_raise net.core.rmem_max 67108864
_dds_sysctl_raise net.core.wmem_max 67108864
_dds_sysctl_raise net.core.rmem_default 8388608
_dds_sysctl_raise net.core.wmem_default 8388608
# USB buffer for libusb cameras (kernel default 16 MB for all devices together). The Gemini
# 336L streams through usbfs and now and then delivers a truncated MJPEG colour frame
# ("Color filter process failed", 2026-12-02); 128 MB is the usual value for USB3 cameras.
# Only raised, gone after a host reboot; a camera started earlier keeps its old transfers.
_usbfs=/sys/module/usbcore/parameters/usbfs_memory_mb
if [ -w "$_usbfs" ] && [ "$(cat "$_usbfs")" -gt 0 ] && [ "$(cat "$_usbfs")" -lt 128 ]; then
  echo 128 2>/dev/null > "$_usbfs" || true
fi
unset _usbfs
unset -f _dds_sysctl_raise
