#!/usr/bin/env bash
# One-time setup on the airside Pi (the host OS, not the Docker container).
#
# Makes the Pi's Ethernet port hand out an address to any laptop plugged into
# it, so pull_bags.py can always reach the Pi at 10.42.0.1 over a cable.
# Uses NetworkManager's "shared" mode, the default on Raspberry Pi OS Bookworm.
#
#   sudo ./setup_bag_link.sh --dry-run   # show what would change
#   sudo ./setup_bag_link.sh             # apply
#   sudo ./setup_bag_link.sh --undo      # remove it again
#
# While this is active, the Ethernet port can't be used to plug the Pi into a
# router for internet. Wi-Fi is not touched.

set -euo pipefail

CON="airside-bag-link"
IFACE="eth0"
ADDR="10.42.0.1/24"
DRY_RUN=0
UNDO=0
FORCE=0

usage() {
    sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'
    echo "Options: --dry-run  --undo  --force  --interface <name> (default eth0)"
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --dry-run) DRY_RUN=1 ;;
        --undo) UNDO=1 ;;
        --force) FORCE=1 ;;
        --interface) IFACE="${2:?--interface needs a name}"; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
    shift
done

run() {
    echo "+ $*"
    if [[ $DRY_RUN -eq 0 ]]; then
        "$@"
    fi
}

die() {
    echo "Error: $*" >&2
    exit 1
}

if [[ $DRY_RUN -eq 0 && $EUID -ne 0 ]]; then
    die "run with sudo (or add --dry-run to only show the changes)"
fi
command -v nmcli >/dev/null || die "nmcli not found. This needs NetworkManager (Raspberry Pi OS Bookworm or newer)."
[[ "$(nmcli -t -f RUNNING general)" == "running" ]] || die "NetworkManager is not running."

profile_exists() {
    nmcli -t -f NAME connection show | grep -xF "$CON" >/dev/null
}

if [[ $UNDO -eq 1 ]]; then
    if profile_exists; then
        run nmcli connection delete "$CON"
        echo "Removed. $IFACE goes back to its previous settings."
    else
        echo "Nothing to undo: no '$CON' connection."
    fi
    exit 0
fi

nmcli -t -f DEVICE device | grep -xF "$IFACE" >/dev/null \
    || die "no network interface called '$IFACE'. See: nmcli device"

# Shared mode runs dnsmasq to hand out addresses.
if ! command -v dnsmasq >/dev/null; then
    die "dnsmasq is missing. Install it first (needs internet): sudo apt install dnsmasq-base"
fi

# Don't silently take over a port that is already in use for something else.
active="$(nmcli -t -f GENERAL.CONNECTION device show "$IFACE" | cut -d: -f2-)"
if [[ -n "$active" && "$active" != "--" && "$active" != "$CON" && $FORCE -eq 0 ]]; then
    die "$IFACE is currently used by the connection '$active'.
Taking it over would cut that link (for example, internet through a router).
If that's fine, run again with --force. Undo any time with --undo."
fi

settings=(
    ipv4.method shared
    ipv4.addresses "$ADDR"
    ipv6.method disabled
    connection.autoconnect yes
    connection.autoconnect-priority 100
)
if profile_exists; then
    run nmcli connection modify "$CON" connection.interface-name "$IFACE" "${settings[@]}"
else
    run nmcli connection add type ethernet ifname "$IFACE" con-name "$CON" "${settings[@]}"
fi

# Activation fails while no cable is plugged in; NetworkManager brings it up
# by itself when one is.
if [[ $DRY_RUN -eq 0 ]]; then
    nmcli connection up "$CON" >/dev/null 2>&1 \
        || echo "Not active yet: it will start when a cable is plugged into $IFACE."
fi

# pull_bags.py logs in over SSH.
if ! systemctl is-enabled --quiet ssh 2>/dev/null; then
    run systemctl enable --now ssh
fi

bags_dir="$(cd "$(dirname "$0")/.." && pwd)/data/bags"
pi_user="${SUDO_USER:-$(logname 2>/dev/null || echo "<pi user>")}"
echo
echo "Done. Plug a laptop into $IFACE and run, from the repo on the laptop:"
echo "  python3 airside/scripts/pull_bags.py --user $pi_user --remote-dir $bags_dir"
