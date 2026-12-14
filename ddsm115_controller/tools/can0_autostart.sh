#!/bin/bash
# Install a device-specific hotplug rule. Never trigger devices or start ROS.
set -euo pipefail
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
file=/etc/udev/rules.d/90-cyber-cat-can0.rules
marker='# Managed by Cyber Cat can0_autostart.sh'
device=/sys/class/net/can0/device

rule() {
    [[ -d $device && $(basename "$(readlink -f "$device/driver")") == gs_usb &&
       $(cat /sys/class/net/can0/type) == 280 &&
       $(cat "$device/../idVendor") == 1d50 && $(cat "$device/../idProduct") == 606f ]] ||
        { echo 'Expected CANable gs_usb (1d50:606f) on can0.' >&2; return 1; }
    local serial
    serial=$(cat "$device/../serial")
    [[ $serial =~ ^[a-zA-Z0-9_-]+$ ]] ||
        { echo 'Cannot identify adapter by serial number.' >&2; return 1; }
    echo "$marker"
    printf '%s\n' "ACTION==\"add\", SUBSYSTEM==\"net\", KERNEL==\"can0\", ATTR{type}==\"280\", ATTRS{idVendor}==\"1d50\", ATTRS{idProduct}==\"606f\", ATTRS{serial}==\"$serial\", RUN+=\"/bin/sh -c '/usr/sbin/ip link set dev can0 type can bitrate 1000000 && /usr/sbin/ip link set dev can0 up'\""
}

case ${1:-} in
    preview) rule; exit ;;
    install|remove) ;;
    *) echo "Usage: $0 preview|install|remove" >&2; exit 2 ;;
esac
(( EUID == 0 )) || { echo 'Administrator authentication required.' >&2; exit 1; }
if [[ -L $file ]] || { [[ -e $file ]] && [[ $(head -n 1 "$file") != "$marker" ]]; }; then
    echo "Refusing to replace an unrelated rule: $file" >&2
    exit 1
fi
if [[ $1 == install ]]; then
    tmp=$(mktemp /etc/udev/rules.d/.cyber-cat.XXXXXX)
    trap 'rm -f -- "$tmp"' EXIT
    rule >"$tmp"
    chmod 0644 "$tmp"
    mv -fT -- "$tmp" "$file"
elif [[ -e $file ]]; then
    rm -- "$file"
fi
udevadm control --reload-rules
echo 'Rule update complete. The current interface state was left unchanged.'
