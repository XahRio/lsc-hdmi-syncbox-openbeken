#!/bin/sh
# Upload a (cleaned) .rbl to an OpenBeken device running on the LSC HDMI Sync
# Box and reboot ONLY if the device reports that it received the whole file.
#
# Usage:  ota_upload.sh <box-ip> <image.rbl>
set -e

IP="${1:?usage: ota_upload.sh <box-ip> <image.rbl>}"
FILE="${2:?usage: ota_upload.sh <box-ip> <image.rbl>}"

SIZE=$(wc -c < "$FILE" | tr -d ' ')
RESP=$(curl -s -m 240 -X POST --data-binary "@$FILE" "http://$IP/api/ota")
echo "device answered: $RESP  (expected size $SIZE)"

if printf '%s' "$RESP" | grep -q "\"size\":$SIZE"; then
    curl -s -m 10 -X POST "http://$IP/api/reboot" || true
    echo
    echo "rebooting into the new firmware"
else
    echo "OTA INCOMPLETE - do NOT reboot." >&2
    echo "If the box is already gone: cut power ~5 s (bootloader falls back to" >&2
    echo "the previous firmware), then upload again." >&2
    exit 1
fi
