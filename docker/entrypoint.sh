#!/usr/bin/env bash
# Starts one board in Renode inside the container.
#
# Environment (set per board in compose.yaml):
#   BOARD         name used in log prefixes, e.g. cerberus-3
#   RESC          absolute path of the board's .resc (sets up the machine and starts it)
#   ELF           absolute path of the firmware ELF (passed to the script as $bin)
#   LOG_PORT      TCP port for the board's defmt UART stream (passed as $logport)
#   MONITOR_PORT  TCP port for the Renode monitor (telnet/nc), default 1234
#   CAN_IF        host SocketCAN interface to bridge the board's "canHub" to (e.g. vcan0); empty = no bridge
#   TAP           host TAP interface to bridge the board's "ethSwitch" to; empty = no bridge
#   RENODE_LOG_LEVEL  Renode's own log level: 0 noisy debug, 1 info, 2 warning, 3 error (default, keeps the firmware logs readable)
#   DECODE_LOGS   1 (default) = decode defmt in the container and print it to stdout.
#                 0 = leave LOG_PORT free for your own `nc ... | defmt-print` on the host.
set -euo pipefail

: "${BOARD:?BOARD is not set}"
: "${RESC:?RESC is not set}"
: "${ELF:?ELF is not set}"
: "${LOG_PORT:?LOG_PORT is not set}"
MONITOR_PORT="${MONITOR_PORT:-1234}"
CAN_IF="${CAN_IF:-}"
TAP="${TAP:-}"
DECODE_LOGS="${DECODE_LOGS:-1}"
RENODE_LOG_LEVEL="${RENODE_LOG_LEVEL:-3}"

log() { echo "[$BOARD] $*"; }

[[ -f "$RESC" ]] || { log "ERROR: script not found: $RESC"; exit 1; }
if [[ ! -f "$ELF" ]]; then
    log "ERROR: firmware not found: $ELF"
    # ELF is <workspace>/target/<triple>/release/<board>
    log "Build it on the host first, e.g.: cd $(dirname "$(dirname "$(dirname "$(dirname "$ELF")")")")/$BOARD && cargo build --release --features renode"
    exit 1
fi

# Monitor commands, run in order. The renode/ folder goes on Renode's search path
# so scripts can include files by relative name.
cmds=(
    "logLevel $RENODE_LOG_LEVEL"
    "path add @$(dirname "$RESC")"
    "\$bin=@$ELF"
    "\$logport=$LOG_PORT"
    "include @$RESC"
)

if [[ -n "$CAN_IF" ]]; then
    if [[ -e "/sys/class/net/$CAN_IF" ]]; then
        log "CAN: bridging canHub <-> host $CAN_IF"
        cmds+=("machine CreateSocketCANBridge \"socketcan\" \"$CAN_IF\"" "connector Connect socketcan canHub")
    else
        log "WARNING: CAN interface '$CAN_IF' not found on the host, running without a CAN bridge."
        log "         Create it with: sudo modprobe vcan && sudo ip link add dev $CAN_IF type vcan && sudo ip link set up $CAN_IF"
    fi
fi

if [[ -n "$TAP" ]]; then
    if [[ -e "/sys/class/net/$TAP" ]]; then
        log "Ethernet: bridging ethSwitch <-> host $TAP"
        cmds+=("emulation CreateTap \"$TAP\" \"tap\"" "connector Connect host.tap ethSwitch")
    else
        log "WARNING: TAP interface '$TAP' not found on the host, running without an Ethernet bridge."
    fi
fi

renode_args=(--disable-gui --plain --port "$MONITOR_PORT")
for c in "${cmds[@]}"; do renode_args+=(-e "$c"); done

log "Renode monitor: nc localhost $MONITOR_PORT (or telnet)"
renode "${renode_args[@]}" &
renode_pid=$!
trap 'kill $renode_pid 2>/dev/null || true' TERM INT

if [[ "$DECODE_LOGS" == "1" ]]; then
    # Wait for the board's log socket, then decode defmt frames to stdout.
    for _ in $(seq 1 120); do
        nc -z 127.0.0.1 "$LOG_PORT" 2>/dev/null && break
        kill -0 $renode_pid 2>/dev/null || break
        sleep 0.5
    done
    log "defmt logs from port $LOG_PORT:"
    defmt-print -e "$ELF" tcp --host 127.0.0.1 --port "$LOG_PORT" 2>&1 | sed -u "s/^/[$BOARD] /" &
else
    log "defmt stream on port $LOG_PORT: nc localhost $LOG_PORT | defmt-print -e $ELF"
fi

wait $renode_pid
