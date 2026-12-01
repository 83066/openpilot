#!/usr/bin/env python3
"""Boot this C3's WCN3990 into EDL mode and validate its ROM version."""
import argparse
import struct
import time

import serial

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--off', action='store_true')
args = parser.parse_args()
pulses = ((2400, b'\xc0'),) if args.off else ((2400, b'\xc0'), (115200, b'\xfc'))

with serial.Serial('/dev/ttyHS1', 2400, timeout=2, rtscts=False) as uart:
  for baud, pulse in pulses:
    uart.baudrate = baud
    uart.rtscts = False
    uart.rts = False
    uart.write(pulse)
    uart.flush()
    time.sleep(0.0002)
    uart.rts = True
    uart.rtscts = True
  time.sleep(0.1)

if args.off:
  raise SystemExit(0)

with serial.Serial('/dev/ttyHS1', 115200, timeout=2, rtscts=True) as uart:
  uart.reset_input_buffer()
  uart.write(bytes.fromhex('0100fc0119'))
  uart.flush()
  header = uart.read(3)
  if header != bytes.fromhex('04ff0e'):
    raise ValueError(f'Unexpected EDL header: {header.hex()}')
  body = uart.read(header[2])
  if len(body) != 14 or body[:2] != bytes.fromhex('0002'):
    raise ValueError(f'Unexpected EDL version response: {body.hex()}')
  product, patch, rom, soc = struct.unpack('<IHHI', body[2:])
  if (product, rom, soc) != (0xa, 0x201, 0x40010214):
    raise ValueError('ROM does not match this C3 firmware package')
  print('QCA_ROM_VERSION_OK', hex(product), hex(patch), hex(rom), hex(soc))
