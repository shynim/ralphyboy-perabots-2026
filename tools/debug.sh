#!/usr/bin/env bash
# Mac version of debug.ps1. Debug build (WiFi telemetry ON) in build_debug/. Always passes the full config,
# because idf.py does not remember SDKCONFIG / SDKCONFIG_DEFAULTS: a bare "idf.py -B build_debug ..." can
# silently rebuild WITHOUT WiFi.
#
#   tools/debug.sh                     build + flash + monitor (port auto-found, see idf_env.sh)
#   tools/debug.sh build               build only
#   tools/debug.sh -p /dev/cu.X flash  other port
#   tools/debug.sh ota                 build + upload over WiFi (tools/ota.py; robot idle, same hotspot, no cable)
#
# Competition build (no radio) stays the plain: idf.py -p "$PERABOT_PORT" flash monitor
# no "set -u": the IDF activation script reads unset variables
root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root" || exit 1

if [ "${1:-}" = "-p" ]; then PERABOT_PORT="$2"; export PERABOT_PORT; shift 2; fi
# shellcheck disable=SC1091
source "$root/tools/idf_env.sh" || exit 1

if [ ! -f sdkconfig.wifi ]; then
    echo "sdkconfig.wifi missing: copy sdkconfig.wifi.example and fill in your hotspot." >&2
    exit 1
fi
actions=("$@")
[ ${#actions[@]} -eq 0 ] && actions=(flash monitor)

cfg=(-B build_debug -D SDKCONFIG=build_debug/sdkconfig
     -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.debug;sdkconfig.wifi")

# 1) Build, 2) refuse to flash unless the radio really is in this firmware, 3) flash/monitor.
idf.py "${cfg[@]}" build || exit $?
if ! grep -q "CONFIG_PERABOT_TELEM_WIFI 1" build_debug/config/sdkconfig.h; then
    echo "build_debug was configured WITHOUT WiFi. Delete build_debug/sdkconfig and run this script again." >&2
    exit 1
fi
echo "debug build OK: WiFi telemetry is in this firmware."

if [ "${actions[0]}" = ota ]; then
    exec python3 "$root/tools/ota.py" --bin build_debug/perabot.bin
fi

rest=()
for a in "${actions[@]}"; do [ "$a" != build ] && rest+=("$a"); done
if [ ${#rest[@]} -gt 0 ]; then
    if [ -z "${PERABOT_PORT:-}" ]; then echo "no robot serial port found (plug it in, or -p /dev/cu.X)" >&2; exit 1; fi
    exec idf.py "${cfg[@]}" -p "$PERABOT_PORT" "${rest[@]}"
fi
