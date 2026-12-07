#!/usr/bin/env bash
# Live microscope view. Stops the flight service for the duration and
# restarts it on exit, because the camera cannot be opened twice.
set -euo pipefail

was_active=0
if systemctl is-active --quiet stard.service; then
    was_active=1
    echo "Stopping stard.service for the preview..."
    sudo systemctl stop stard.service
fi

# Restart the service whatever happens, including Ctrl+C and errors.
cleanup() {
    if [ "$was_active" -eq 1 ]; then
        echo "Restarting stard.service..."
        sudo systemctl start stard.service
    fi
}
trap cleanup EXIT

echo "Preview running. Press Ctrl+C to stop."
rpicam-hello --timeout 0 --width 1640 --height 1232
