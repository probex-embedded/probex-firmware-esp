#!/usr/bin/env python3
"""Desktop helper for provisioning Wi-Fi credentials on ProbeX ESP devices over BLE.

Uses the esp_prov tool bundled with the project's network_provisioning component.
Example:
  python3 tools/ble_provision.py --name PROBEX-A1B2C3 --ssid MyWiFi --pass secret
"""
import argparse
import importlib
import os
import subprocess
import sys
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description="Provision ProbeX ESP Wi-Fi over BLE")
    parser.add_argument("--name", required=True, help="BLE advertising name (e.g. PROBEX-A1B2C3)")
    parser.add_argument("--pop", default="probex1234",
                        help="Proof-of-Possession string (default: probex1234)")
    parser.add_argument("--ssid", required=True, help="Target 2.4 GHz Wi-Fi SSID")
    parser.add_argument("--pass", dest="password", required=True, help="Target Wi-Fi password")
    args = parser.parse_args()

    if not os.environ.get("IDF_PATH"):
        print("Error: activate ESP-IDF (source export.sh) before provisioning.", file=sys.stderr)
        return 1
    esp_prov = (Path(__file__).resolve().parents[1] / "managed_components" /
                "espressif__network_provisioning" / "tool" / "esp_prov" / "esp_prov.py")
    if not esp_prov.is_file():
        print("Error: network_provisioning tool not found. Configure the C6 project "
              "with idf.py first to fetch its dependencies.", file=sys.stderr)
        return 1

    try:
        for name in ("google.protobuf", "bleak", "cryptography"):
            importlib.import_module(name)
    except ImportError as exc:
        print(f"Missing BLE provisioning dependency ({exc}). Enable the ESP-IDF "
              "test-specific Python dependencies and re-activate the IDF environment.",
              file=sys.stderr)
        return 1

    cmd = [
        sys.executable,
        str(esp_prov),
        "--transport", "ble",
        "--service_name", args.name,
        "--sec_ver", "1",
        "--pop", args.pop,
        "--ssid", args.ssid,
        "--passphrase", args.password,
    ]
    print(f"Provisioning {args.name} via BLE (pop={args.pop})", flush=True)
    rc = subprocess.call(cmd)
    if rc == 0:
        host = args.name.lower()
        print("\nProvisioning finished. mDNS is disabled by default; find the IP via:")
        print("  1) Serial console (USB port, 115200 baud): type 'wifi-status'")
        print(f"  2) Router DHCP client list: look for hostname '{host}'")
        print("Then test connection with:")
        print("  probex-cli --probe tcp://<IP>:7799 probe-info")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
