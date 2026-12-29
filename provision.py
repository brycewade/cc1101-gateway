#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["esptool>=5", "esp-idf-nvs-partition-gen"]
# ///
"""Write Wi-Fi, broker and certificate settings to the board over USB.

Only the config partition changes, so no firmware rebuild is needed.
"""
import argparse
import csv
import getpass
import pathlib
import subprocess
import sys
import tempfile

OFFSET, SIZE = "0x12000", "0x6000"  # "config" in partitions.csv

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("--port", required=True)
p.add_argument("--clear", action="store_true", help="erase the settings and exit")
p.add_argument("--certs", type=pathlib.Path, help="folder with <name>.crt, <name>.key and broker-ca.pem")
p.add_argument("--broker", help="for example mqtts://broker.example.org:8883")
p.add_argument("--ntp", help="time server host name")
args = p.parse_args()

esptool = [sys.executable, "-m", "esptool", "--chip", "esp32s3", "--port", args.port]
if args.clear:
    sys.exit(subprocess.call(esptool + ["erase-region", OFFSET, SIZE]))
if not (args.certs and args.broker and args.ntp):
    p.error("--certs, --broker and --ntp are required")

folder = args.certs.resolve()
name = folder.name
files = {"ca": folder / "broker-ca.pem", "cert": folder / f"{name}.crt", "key": folder / f"{name}.key"}
for f in files.values():
    if not f.is_file():
        sys.exit(f"missing {f}")

ssid = input("Wi-Fi SSID: ")
password = getpass.getpass("Wi-Fi password: ")

# The temporary folder is readable only by you and is deleted on exit.
with tempfile.TemporaryDirectory() as tmp:
    table, image = pathlib.Path(tmp, "config.csv"), pathlib.Path(tmp, "config.bin")
    with table.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["key", "type", "encoding", "value"])
        w.writerow(["gateway", "namespace", "", ""])
        for k, v in {"gateway_id": name, "ssid": ssid, "password": password,
                     "broker": args.broker, "ntp": args.ntp}.items():
            w.writerow([k, "data", "string", v])
        for k, f in files.items():
            w.writerow([k, "file", "string", f])
    subprocess.run([sys.executable, "-m", "esp_idf_nvs_partition_gen", "generate",
                    str(table), str(image), SIZE], check=True, stdout=subprocess.DEVNULL)
    sys.exit(subprocess.call(esptool + ["write-flash", OFFSET, str(image)]))
