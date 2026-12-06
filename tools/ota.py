#!/usr/bin/env python3
"""Flash the robot over WiFi (debug builds; see components/perabot_hal/include/ota.h).

    python3 tools/ota.py                       # upload build_debug/perabot.bin (tools/debug.sh build first)
    python3 tools/ota.py --bin build/perabot.bin   # the radio-free competition build (no OTA after it: button 1
                                                   # held 3 s while idle boots back to the debug build)
    python3 tools/ota.py --info                # what the robot runs now
    python3 tools/ota.py --ip 172.20.10.5      # skip discovery

The robot must be idle (waiting / done / stopped) and on the same hotspot as this Mac. Steps: find the robot (UDP
"PBTQ" broadcast on the telemetry port, works while the dashboard is connected), upload the .bin (HTTP POST, key =
the hotspot password from sdkconfig.wifi), wait for the reboot, check that the new image is the one running.
A failed or cut upload changes nothing on the robot; just run it again.
"""

import argparse
import json
import os
import re
import socket
import struct
import sys
import time
import urllib.error
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
UDP_PORT = 47269   # tuning::telem_udp_port
HTTP_PORT = 8032   # tuning::ota_http_port


def read_key():
    path = os.path.join(ROOT, "sdkconfig.wifi")
    try:
        text = open(path).read()
    except OSError:
        sys.exit(f"no {path}: the upload key is the hotspot password set there")
    m = re.search(r'^CONFIG_PERABOT_TELEM_WIFI_PASSWORD="(.*)"\s*$', text, re.M)
    if not m or not m.group(1):
        sys.exit("CONFIG_PERABOT_TELEM_WIFI_PASSWORD missing in sdkconfig.wifi")
    return m.group(1)


def find_robot(timeout_s=6.0):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.settimeout(0.5)
    end = time.time() + timeout_s
    while time.time() < end:
        for dst in ("255.255.255.255", "<broadcast>"):
            try:
                s.sendto(b"PBTQ", (dst, UDP_PORT))
            except OSError:
                pass
        try:
            data, addr = s.recvfrom(64)
            if data[:4] == b"PBTI":
                return addr[0]
        except socket.timeout:
            pass
    return None


def app_desc(path):
    """esp_app_desc_t from a .bin: after the 24-byte image header and the first 8-byte segment header."""
    with open(path, "rb") as f:
        head = f.read(32 + 256)
    if len(head) < 32 + 176 or head[0] != 0xE9:
        sys.exit(f"{path} is not an ESP app image")
    d = head[32:]
    if struct.unpack_from("<I", d, 0)[0] != 0xABCD5432:
        sys.exit(f"{path}: no app description (not an IDF app?)")
    s = lambda o, n: d[o:o + n].split(b"\0")[0].decode(errors="replace")
    return {"project": s(48, 32), "built": f"{s(96, 16)} {s(80, 16)}", "elf_sha256": d[144:152].hex()}


def get_info(ip, timeout=3.0):
    with urllib.request.urlopen(f"http://{ip}:{HTTP_PORT}/info", timeout=timeout) as r:
        return json.loads(r.read().decode())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bin", default=os.path.join(ROOT, "build_debug", "perabot.bin"))
    ap.add_argument("--ip", help="robot IP (default: found on the hotspot)")
    ap.add_argument("--info", action="store_true", help="only show what the robot runs")
    args = ap.parse_args()

    ip = args.ip or find_robot()
    if not ip:
        sys.exit("robot not found: is it on, in a DEBUG build (tools/debug.sh), on the same hotspot?")
    try:
        now = get_info(ip)
    except (urllib.error.URLError, OSError) as e:
        sys.exit(f"robot at {ip} has no OTA server ({e}): flash this once by cable (tools/debug.sh)")
    print(f"robot {ip}: {now['project']} {now['elf_sha256']} built {now['built']} in {now['slot']}"
          + ("  (NOT confirmed yet)" if now.get("pending") else ""))
    if args.info:
        return

    new = app_desc(args.bin)
    size = os.path.getsize(args.bin)
    print(f"upload {args.bin}: {new['project']} {new['elf_sha256']} built {new['built']}, {size / 1024:.0f} KB")
    if new["elf_sha256"] == now["elf_sha256"]:
        print("(same image as running: uploading anyway)")
    data = open(args.bin, "rb").read()
    req = urllib.request.Request(f"http://{ip}:{HTTP_PORT}/ota", data=data, method="POST",
                                 headers={"X-Perabot-Key": read_key(), "Content-Type": "application/octet-stream"})
    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=120) as r:
            print(f"robot: {r.read().decode()} ({time.time() - t0:.1f} s, {size / 1024 / (time.time() - t0):.0f} KB/s)")
    except urllib.error.HTTPError as e:
        sys.exit(f"robot refused ({e.code}): {e.read().decode(errors='replace')}")
    except (urllib.error.URLError, OSError) as e:
        sys.exit(f"upload failed ({e}): nothing changed on the robot, run it again")

    print("waiting for the reboot ...", end="", flush=True)
    time.sleep(3.0)
    end = time.time() + 40.0
    info = None
    while time.time() < end:
        try:
            info = get_info(ip, timeout=2.0)
            break
        except (urllib.error.URLError, OSError):
            ip2 = find_robot(2.0)  # the hotspot may give it a new address
            if ip2:
                ip = ip2
            print(".", end="", flush=True)
    print()
    if info is None:
        if new["project"] != now["project"]:
            sys.exit("no answer: an image without OTA (another bench?) runs now. A reset goes back to the old one.")
        sys.exit("no answer after 40 s: check the serial log; a crash at boot rolls back to the old image")
    ok = info["elf_sha256"] == new["elf_sha256"]
    print(f"robot {ip}: {info['project']} {info['elf_sha256']} built {info['built']} in {info['slot']}"
          + ("  (confirms itself ~10 s after boot)" if info.get("pending") else ""))
    if not ok:
        sys.exit("the robot runs a DIFFERENT image: the new one was rolled back (crash at boot?)")
    print("OTA done: new image running")


if __name__ == "__main__":
    main()
