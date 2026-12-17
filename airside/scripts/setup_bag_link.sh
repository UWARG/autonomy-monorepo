#!/usr/bin/env bash
# One-time setup on the airside Pi (the host OS, not the Docker container).
#
# Makes the Pi's Ethernet port hand out an address to any laptop plugged into
# it, so pull_bags.py can always reach the Pi at 10.42.0.1 over a cable.
# Uses NetworkManager's "shared" mode, the default on Raspberry Pi OS Bookworm.
#
#   sudo bash airside/scripts/setup_bag_link.sh --dry-run   # show what would change
#   sudo bash airside/scripts/setup_bag_link.sh             # apply
#   sudo bash airside/scripts/setup_bag_link.sh --undo      # remove it again
#
# While this is on, never plug the Pi's Ethernet into a shared network (lab
# switch, wall jack): it would hand out addresses to everyone on it.

set -euo pipefail
PATH="$PATH:/usr/sbin:/sbin"  # dnsmasq lives in sbin, which isn't on a normal user's PATH

CON="airside-bag-link"
IFACE="eth0"
ADDR="10.42.0.1/24"
# NetworkManager passes this folder to the dnsmasq it runs for shared mode.
# Empty options stop it telling laptops to send their internet traffic and DNS
# through the Pi (it has no internet at the field).
DNSMASQ_CONF="/etc/NetworkManager/dnsmasq-shared.d/airside-bag-link.conf"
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
        --interface)
            [[ $# -ge 2 && "$2" != -* ]] || { echo "--interface needs a name, e.g. eth0" >&2; exit 2; }
            IFACE="$2"; shift ;;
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
    else
        echo "No '$CON' connection to remove."
    fi
    if [[ -e "$DNSMASQ_CONF" ]]; then
        run rm -f "$DNSMASQ_CONF"
    fi
    if [[ $DRY_RUN -eq 1 ]]; then
        echo "Dry run: nothing was changed."
    else
        echo "Removed. Reboot (or run: sudo systemctl restart NetworkManager) to get normal"
        echo "Ethernet back, e.g. for plugging the Pi into a router."
    fi
    exit 0
fi

nmcli -t -f DEVICE device | grep -xF "$IFACE" >/dev/null \
    || die "no network interface called '$IFACE'. See: nmcli device"
if nmcli -t -f DEVICE,STATE device | grep -xF "$IFACE:unmanaged" >/dev/null; then
    die "NetworkManager doesn't manage $IFACE (another tool such as dhcpcd does), so this can't set it up."
fi

# Shared mode runs dnsmasq to hand out addresses.
command -v dnsmasq >/dev/null \
    || die "dnsmasq is missing. Install it first (needs internet): sudo apt install dnsmasq-base"
systemctl cat ssh >/dev/null 2>&1 \
    || die "no ssh service. Install it first (needs internet): sudo apt install openssh-server"

# Don't take over a port that is in use, or saved for use, by something else.
active="$(nmcli -t -f GENERAL.CONNECTION device show "$IFACE" | cut -d: -f2-)"
if [[ -n "$active" && "$active" != "--" && "$active" != "$CON" && $FORCE -eq 0 ]]; then
    die "$IFACE is currently used by the connection '$active'.
Taking it over would cut that link (for example, internet through a router).
If that's fine, run again with --force. Undo any time with --undo."
fi
while IFS=: read -r name type file; do
    [[ "$type" == "802-3-ethernet" && "$name" != "$CON" && "$file" == /etc/* ]] || continue
    bound="$(nmcli -g connection.interface-name connection show "$name" 2>/dev/null || true)"
    if [[ ( -z "$bound" || "$bound" == "$IFACE" ) && $FORCE -eq 0 ]]; then
        die "a saved Ethernet connection '$name' could also use $IFACE (someone set the
Pi up to use Ethernet for a network). Check with the team first; if it's fine,
run again with --force. Never plug the Pi into a shared network while this is on."
    fi
done < <(nmcli -t -f NAME,TYPE,FILENAME connection show)

# SSH first, so a failure here doesn't leave the network half changed.
run systemctl enable --now ssh

if [[ $DRY_RUN -eq 0 ]]; then
    mkdir -p "$(dirname "$DNSMASQ_CONF")"
    printf 'dhcp-option=option:router\ndhcp-option=option:dns-server\n' > "$DNSMASQ_CONF"
fi
echo "+ write $DNSMASQ_CONF (don't route laptops' internet or DNS through the Pi)"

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

# With no cable, activation can't happen yet; NetworkManager brings the link up
# by itself when one is plugged in. With a cable, a failure is a real problem.
if [[ "$(cat "/sys/class/net/$IFACE/carrier" 2>/dev/null || echo 0)" == "1" ]]; then
    run nmcli connection up "$CON"
else
    echo "(No cable in $IFACE yet: the link starts by itself when one is plugged in.)"
fi

script_dir="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
bags_dir="$(dirname "$script_dir")/data/bags"
pi_user="${SUDO_USER:-$(logname 2>/dev/null || echo "<pi user>")}"
echo
if [[ $DRY_RUN -eq 1 ]]; then
    echo "Dry run: nothing was changed."
else
    echo "Done. Plug a laptop into $IFACE and run, from the repo on the laptop:"
    echo "  python3 airside/scripts/pull_bags.py --user $pi_user --remote-dir \"$bags_dir\""
fi
