#!/usr/bin/env python3
"""Upload the built firmware using the per-device ignored local OTA credential."""
import argparse
from pathlib import Path
import re
import subprocess
import sys
ap = argparse.ArgumentParser()
ap.add_argument('--device-ip', required=True)
args = ap.parse_args()
root = Path(__file__).resolve().parents[1]
password = re.search(r'#define LIDAR_OTA_PASSWORD "([a-f0-9]+)"',
                     (root/'include/UpdateSecrets.hpp').read_text()).group(1)
espota = Path.home()/'.platformio/packages/framework-arduinoespressif8266/tools/espota.py'
firmware = root/'.pio/build/esp12e/firmware.bin'
if not firmware.exists(): raise SystemExit('Build firmware with pio run first.')
raise SystemExit(subprocess.call([sys.executable, str(espota), '-i', args.device_ip,
                                  '-a', password, '-f', str(firmware)]))
