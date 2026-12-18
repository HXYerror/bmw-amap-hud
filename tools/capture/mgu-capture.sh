#!/bin/zsh
# Manage the safe 1fps MGU -> USB screen collector from macOS over ENET or Hotspot.
# Usage:
#   ./tools/capture/mgu-capture.sh start   [--usb-label MUSIC]   # Upload to /tmp (RAM) & start in background
#   ./tools/capture/mgu-capture.sh status                        # Print live telemetry (frames, CPU%, RSS, SysAvail, USBFree)
#   ./tools/capture/mgu-capture.sh stop                          # Cleanly stop collector & flush USB
#   ./tools/capture/mgu-capture.sh logs                          # Tail collector log

set -euo pipefail

SCRIPT_DIR="${0:A:h}"
REPO_ROOT="${SCRIPT_DIR:h:h}"
DEFAULT_KEY_FILE="$HOME/.ssh/mgu_id_rsa"
for cand in "$REPO_ROOT"/WBA*/id_rsa(N) "$REPO_ROOT"/WBS*/id_rsa(N) "$REPO_ROOT"/WBY*/id_rsa(N) "$REPO_ROOT"/LBV*/id_rsa(N); do
    if [[ -f "$cand" ]]; then
        DEFAULT_KEY_FILE="$cand"
        break
    fi
done
KEY_FILE="${MGU_SSH_KEY:-$DEFAULT_KEY_FILE}"
ENET_HOST="${MGU_ENET_HOST:-169.254.166.242}"
WIFI_HOST="${MGU_WIFI_HOST:-172.16.222.97}"

if [[ ! -f "$KEY_FILE" ]]; then
    echo "Error: SSH key not found at $KEY_FILE" >&2
    exit 1
fi
chmod 600 "$KEY_FILE" 2>/dev/null || true

# Auto-detect connection route: ENET interface with 169.254.x.x or Car Wi-Fi Hotspot (172.16.222.97)
SSH_ARGS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR -o ConnectTimeout=4 -i "$KEY_FILE")
SCP_ARGS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR -o ConnectTimeout=4 -i "$KEY_FILE")
TARGET_HOST=""

find_connection() {
    # 1. Check any en* interface holding a 169.254.x.x link-local IP
    local iface ip
    for iface in $(ifconfig -l); do
        ip=$(ifconfig "$iface" 2>/dev/null | awk '/inet 169\.254\./ {print $2; exit}')
        if [[ -n "$ip" ]]; then
            if ssh "${SSH_ARGS[@]}" -b "$ip" "root@$ENET_HOST" "true" 2>/dev/null; then
                SSH_ARGS+=(-b "$ip")
                SCP_ARGS+=(-o "BindAddress=$ip")
                TARGET_HOST="$ENET_HOST"
                echo "Connected via ENET ($iface $ip -> $ENET_HOST)"
                return 0
            fi
        fi
    done

    # 2. Check BMW Wi-Fi Hotspot (172.16.222.97)
    if ssh "${SSH_ARGS[@]}" "root@$WIFI_HOST" "true" 2>/dev/null; then
        TARGET_HOST="$WIFI_HOST"
        echo "Connected via Car Wi-Fi Hotspot ($WIFI_HOST)"
        return 0
    fi

    echo "Error: Cannot reach head unit via ENET ($ENET_HOST) or Car Wi-Fi ($WIFI_HOST)." >&2
    echo "Make sure the car is awake and ENET cable (or Car Hotspot) is connected." >&2
    return 1
}

ACTION="${1:-status}"
shift || true

find_connection

case "$ACTION" in
    start)
        echo "Uploading mgu_usb_capture.py to head-unit RAM (/tmp/amap-capture) ..."
        ssh "${SSH_ARGS[@]}" "root@$TARGET_HOST" "mkdir -p /tmp/amap-capture /run/amap-capture"
        scp "${SCP_ARGS[@]}" "$SCRIPT_DIR/mgu_usb_capture.py" "root@$TARGET_HOST:/tmp/amap-capture/mgu_usb_capture.py"
        ssh "${SSH_ARGS[@]}" "root@$TARGET_HOST" "chmod 755 /tmp/amap-capture/mgu_usb_capture.py"

        # Stop any stale instance first
        ssh "${SSH_ARGS[@]}" "root@$TARGET_HOST" '
            if [ -f /run/amap-capture/collector.pid ]; then
                oldpid=$(cat /run/amap-capture/collector.pid 2>/dev/null || true)
                if [ -n "$oldpid" ] && kill -0 "$oldpid" 2>/dev/null; then
                    echo "Stopping previous collector (PID $oldpid) ..."
                    kill -TERM "$oldpid" 2>/dev/null || true
                    sleep 1
                fi
            fi
        '

        echo "Checking mounted USB sticks under /media ..."
        ssh "${SSH_ARGS[@]}" "root@$TARGET_HOST" "grep ' /media/' /proc/mounts || echo 'Warning: No USB mounted under /media yet!'"

        # Launch inside a transient systemd scope with kernel-enforced MemoryLimit=64M so even if Python froze, Linux cgroup kills it
        EXTRA_ARGS="$*"
        ssh "${SSH_ARGS[@]}" "root@$TARGET_HOST" "
            PYTHON_BIN=/var/opt/mgu-python/current/bin/python3
            if [ ! -x \"\$PYTHON_BIN\" ]; then
                echo 'Error: mgu-python not found at /var/opt/mgu-python/current/bin/python3' >&2
                exit 1
            fi
            if command -v systemd-run >/dev/null 2>&1; then
                systemd-run --unit=amap-usb-capture --slice=standard.slice \
                    -p MemoryLimit=64M -p TasksMax=16 -p Nice=15 -p Restart=no \
                    \"\$PYTHON_BIN\" /tmp/amap-capture/mgu_usb_capture.py $EXTRA_ARGS
            else
                nohup \"\$PYTHON_BIN\" /tmp/amap-capture/mgu_usb_capture.py $EXTRA_ARGS >/tmp/amap-capture/stdout.log 2>&1 </dev/null &
            fi
            sleep 1.5
            cat /run/amap-capture/status.json 2>/dev/null || journalctl -u amap-usb-capture -n 20 --no-pager 2>/dev/null || cat /tmp/amap-capture/stdout.log 2>/dev/null
        "
        ;;

    status)
        ssh "${SSH_ARGS[@]}" "root@$TARGET_HOST" '
            echo "=== Collector Status (/run/amap-capture/status.json) ==="
            cat /run/amap-capture/status.json 2>/dev/null || echo "(not running / no status.json)"
            echo ""
            if [ -f /run/amap-capture/collector.pid ]; then
                pid=$(cat /run/amap-capture/collector.pid)
                if kill -0 "$pid" 2>/dev/null; then
                    echo "Process ALIVE (PID $pid)"
                else
                    echo "PID file exists ($pid) but process is NOT running"
                fi
            fi
            echo "=== Mounted USB (/media) ==="
            grep " /media/" /proc/mounts || echo "(no USB stick mounted)"
        '
        ;;

    stop)
        ssh "${SSH_ARGS[@]}" "root@$TARGET_HOST" '
            if command -v systemctl >/dev/null 2>&1 && systemctl is-active --quiet amap-usb-capture.service 2>/dev/null; then
                systemctl stop amap-usb-capture.service
            elif [ -f /run/amap-capture/collector.pid ]; then
                pid=$(cat /run/amap-capture/collector.pid)
                kill -TERM "$pid" 2>/dev/null || true
            fi
            sync
            sleep 1
            echo "Stopped and synced USB filesystem."
            cat /run/amap-capture/status.json 2>/dev/null || true
        '
        ;;

    logs)
        ssh "${SSH_ARGS[@]}" "root@$TARGET_HOST" '
            out_dir=$(grep -o "\"output_dir\": *\"[^\"]*\"" /run/amap-capture/status.json 2>/dev/null | cut -d\" -f4 || true)
            if [ -n "$out_dir" ] && [ -f "$out_dir/collector.log" ]; then
                tail -n 40 "$out_dir/collector.log"
            elif command -v journalctl >/dev/null 2>&1; then
                journalctl -u amap-usb-capture -n 40 --no-pager
            else
                cat /tmp/amap-capture/stdout.log 2>/dev/null || true
            fi
        '
        ;;

    *)
        echo "Usage: $0 {start|status|stop|logs} [extra args for mgu_usb_capture.py]" >&2
        exit 2
        ;;
esac
