# Mac: load ESP-IDF v6.1.1 (EIM install) and find the robot's serial port.
#   source tools/idf_env.sh
#   idf.py build
#   idf.py -p "$PERABOT_PORT" flash monitor      (competition build, no radio)
# Set PERABOT_PORT yourself to skip the port search.

if ! command -v idf.py >/dev/null 2>&1; then
    # shellcheck disable=SC1090
    source "$HOME/.espressif/tools/activate_idf_v6.1.1.sh" >/dev/null 2>&1 || {
        echo "ESP-IDF activation failed: check ~/.espressif/tools/activate_idf_v6.1.1.sh" >&2
        return 1 2>/dev/null || exit 1
    }
fi

# USB-UART bridges (CP210x, CH34x, FTDI) or the S3's native USB. Bluetooth cu.* ports are ignored.
if [ -z "$PERABOT_PORT" ]; then
    # no globs: zsh errors on an unmatched one
    _ports=$(ls /dev | grep -E '^cu\.(usbserial|wchusbserial|SLAB_USBtoUART|usbmodem)' | sed 's#^#/dev/#')
    _n=$(printf '%s\n' "$_ports" | grep -c .)
    if [ "$_n" -eq 1 ]; then
        export PERABOT_PORT="$_ports"
    elif [ "$_n" -gt 1 ]; then
        echo "several serial ports, set PERABOT_PORT to one of:" >&2
        printf '%s\n' "$_ports" | sed 's/^/  /' >&2
    fi
    unset _ports _n
fi
if [ -n "$PERABOT_PORT" ]; then echo "robot port: $PERABOT_PORT" >&2; fi
