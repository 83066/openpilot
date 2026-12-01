#!/bin/bash
set -euo pipefail

modprobe bluetooth
modprobe hci_uart
modprobe bluetooth-power
test -L /sys/bus/platform/devices/vendor:bt_wcn3990/driver
test "$(readlink -f /sys/class/tty/ttyHS1/device/of_node)" = /sys/firmware/devicetree/base/soc/qcom,qup_uart@0x898000
python3 /data/c3-ble/power.py 0
sleep 2
python3 /data/c3-ble/power.py 1
sleep 3
rfkill unblock bluetooth
sleep 1
/usr/local/venv/bin/python3 /data/c3-ble/wcn3990_boot.py
