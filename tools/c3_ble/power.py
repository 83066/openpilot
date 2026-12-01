#!/usr/bin/env python3
import argparse
import fcntl
import subprocess

parser = argparse.ArgumentParser(description='Set WCN3990 Bluetooth power')
parser.add_argument('state', type=int, choices=(0, 1))
args = parser.parse_args()
try:
  if args.state == 0:
    # Bluetooth shares Wi-Fi rails, so regulator votes alone do not power it off.
    subprocess.run(['/usr/local/venv/bin/python3', '/data/c3-ble/wcn3990_boot.py', '--off'], check=True)
finally:
  with open('/dev/btpower', 'r+b', buffering=0) as device:
    fcntl.ioctl(device, 0xbfad, args.state)
