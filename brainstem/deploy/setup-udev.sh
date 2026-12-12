#!/usr/bin/env bash
# Bind persistent udev symlinks (/dev/imu, /dev/yunzhuo) on RDK S100P.
set -euo pipefail

RULES_FILE="/etc/udev/rules.d/99-doso-hardware.rules"
SYMLINK_NAME="yunzhuo"
HINT="YUNZHUO"
DRY_RUN=0
LIST_ONLY=0

usage() {
  cat <<'EOF'
Usage: deploy/setup-udev.sh [options]

Options:
  --list            List detected ttyUSB/ttyACM devices with vid/pid/serial
  --name NAME       Symlink name under /dev/ (e.g. yunzhuo or imu; default: yunzhuo)
  --hint TEXT       Auto-match hint in udev properties (default: YUNZHUO)
  --dry-run         Print rule without writing /etc/udev/rules.d/99-doso-hardware.rules
  -h, --help        Show this help

Examples:
  deploy/setup-udev.sh --list
  sudo deploy/setup-udev.sh --name yunzhuo --hint YUNZHUO
  sudo deploy/setup-udev.sh --name imu --hint CP210
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --list) LIST_ONLY=1; shift ;;
    --name) SYMLINK_NAME="${2:-}"; shift 2 ;;
    --hint) HINT="${2:-}"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage; exit 2 ;;
  esac
done

list_devices() {
  for dev in /dev/ttyUSB* /dev/ttyACM*; do
    [[ -e "$dev" ]] && echo "$dev"
  done
}

device_props() {
  udevadm info -q property -n "$1" 2>/dev/null || true
}

print_device() {
  local dev="$1" props vendor model vid pid serial
  props="$(device_props "$dev")"
  vendor="$(echo "$props" | awk -F= '/^ID_VENDOR=/{print $2; exit}')"
  model="$(echo "$props" | awk -F= '/^ID_MODEL=/{print $2; exit}')"
  vid="$(echo "$props" | awk -F= '/^ID_VENDOR_ID=/{print $2; exit}')"
  pid="$(echo "$props" | awk -F= '/^ID_MODEL_ID=/{print $2; exit}')"
  serial="$(echo "$props" | awk -F= '/^ID_SERIAL_SHORT=/{print $2; exit}')"
  echo "  $dev  vendor=${vendor:-?} model=${model:-?} vid=${vid:-?} pid=${pid:-?} serial=${serial:-?}"
}

if [[ $LIST_ONLY -eq 1 ]]; then
  echo "Detected tty devices:"
  while IFS= read -r dev; do print_device "$dev"; done < <(list_devices)
  exit 0
fi

mapfile -t all < <(list_devices)
[[ ${#all[@]} -gt 0 ]] || { echo "No /dev/ttyUSB* or /dev/ttyACM* found." >&2; exit 1; }

hits=()
for dev in "${all[@]}"; do
  if device_props "$dev" | grep -qi "$HINT"; then
    hits+=("$dev")
  fi
done

if [[ ${#hits[@]} -eq 1 ]]; then
  selected="${hits[0]}"
else
  echo "Candidate devices for /dev/${SYMLINK_NAME}:"
  for i in "${!all[@]}"; do
    printf "  [%d] " "$i"; print_device "${all[$i]}"
  done
  read -r -p "Select index: " idx
  [[ "$idx" =~ ^[0-9]+$ && "$idx" -lt ${#all[@]} ]] || { echo "Invalid index." >&2; exit 1; }
  selected="${all[$idx]}"
fi

props="$(device_props "$selected")"
vid="$(echo "$props" | awk -F= '/^ID_VENDOR_ID=/{print $2; exit}')"
pid="$(echo "$props" | awk -F= '/^ID_MODEL_ID=/{print $2; exit}')"
serial="$(echo "$props" | awk -F= '/^ID_SERIAL_SHORT=/{print $2; exit}')"
[[ -n "$vid" && -n "$pid" ]] || { echo "Missing vid/pid for $selected" >&2; exit 1; }

rule="SUBSYSTEM==\"tty\", ATTRS{idVendor}==\"${vid}\", ATTRS{idProduct}==\"${pid}\""
[[ -n "$serial" ]] && rule+=", ATTRS{serial}==\"${serial}\""
rule+=", MODE=\"0660\", GROUP=\"dialout\", SYMLINK+=\"${SYMLINK_NAME}\""

echo "Selected: $selected"
echo "Rule:     $rule"
[[ $DRY_RUN -eq 1 ]] && exit 0
[[ "$(id -u)" -eq 0 ]] || { echo "Run with sudo to write $RULES_FILE." >&2; exit 1; }

touch "$RULES_FILE"
grep -v "SYMLINK+=\"${SYMLINK_NAME}\"" "$RULES_FILE" > "${RULES_FILE}.tmp" || true
printf "%s\n" "$rule" >> "${RULES_FILE}.tmp"
mv "${RULES_FILE}.tmp" "$RULES_FILE"
udevadm control --reload-rules
udevadm trigger
echo "Done: ls -l /dev/${SYMLINK_NAME}"
