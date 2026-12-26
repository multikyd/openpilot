#!/usr/bin/env bash
# Optional XCAN adapter. Leave channel configuration to the operator.
set -euo pipefail

[[ ! -d /sys/module/peak_usb ]] || exit 0
[[ $(< /VERSION) == 20.8 && $(uname -r) == 4.9.103 && $(uname -m) == aarch64 ]] || exit 0
grep -q '^PRODUCT=c72/11/' /sys/bus/usb/devices/*/uevent || exit 0

cd "$(dirname "$0")"
if ! echo 'e945182e1ef3aaa9e601249a6c6f86cdeda3019007cf2808890d0f04771290dc  peak_usb.ko' | sha256sum --status -c -; then
  logger -t xcan-load "Skipped peak_usb: module checksum mismatch"
  exit 1
fi
if [[ $(zcat /proc/config.gz | sha256sum | cut -d' ' -f1) != 979c691fae9fdb992df8995cbd8c9d3a1ce7147006ba18ed9ea26275d031fb0c ]]; then
  logger -t xcan-load "Skipped peak_usb: kernel configuration mismatch"
  exit 1
fi
# The standalone /data loader can finish while we check the module.
if [[ ! -d /sys/module/peak_usb ]]; then
  if sudo -n /usr/sbin/insmod "$PWD/peak_usb.ko"; then
    logger -t xcan-load "Loaded peak_usb for XCAN"
  elif [[ ! -d /sys/module/peak_usb ]]; then
    logger -t xcan-load "Failed to load peak_usb"
    exit 1
  fi
fi
