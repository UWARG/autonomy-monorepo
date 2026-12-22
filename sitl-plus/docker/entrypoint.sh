#!/usr/bin/env bash
set -euo pipefail

SITL_PLUS_DIR="/app/src"
ARDUPILOT_DIR="/app/src/ardupilot"
LOG_DIR="/app/logs"
export PYTHONUNBUFFERED=1
export SIM_RATE_HZ="${SIM_RATE_HZ:-800}"

mkdir -p "$LOG_DIR"
ready_dir="$(mktemp -d)"
pids=()
cleanup() {
    kill "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
    rm -f "$ready_dir/physics-ready"
    rmdir "$ready_dir"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "[entrypoint] Logs: ${LOG_DIR}/pybullet.log and ${LOG_DIR}/sim_vehicle.log"
SITL_READY_FILE="$ready_dir/physics-ready" /app/.venv/bin/python "$SITL_PLUS_DIR/main.py" \
    > >(tee "${LOG_DIR}/pybullet.log") 2>&1 &
pids+=("$!")

deadline=$((SECONDS + 30))
until [[ -f "$ready_dir/physics-ready" ]]; do
    if ! kill -0 "${pids[0]}" 2>/dev/null || ((SECONDS >= deadline)); then
        echo "[entrypoint] PyBullet failed to start. See ${LOG_DIR}/pybullet.log" >&2
        exit 1
    fi
    sleep 0.1
done

echo "[entrypoint] Starting ArduCopter SITL on TCP 5762"
cd "$ARDUPILOT_DIR"
PATH="/home/devuser/venv-ardupilot/bin:$PATH" env -u DISPLAY python -u ./Tools/autotest/sim_vehicle.py \
    -N -v ArduCopter -f quad --model JSON:127.0.0.1 -w \
    -A "--serial0=tcp:5760 --serial1=tcp:5762" \
    --param "SIM_RATE_HZ=$SIM_RATE_HZ" --param FRAME_CLASS=1 --param FRAME_TYPE=1 \
    --no-extra-ports --out udpout:host.docker.internal:14550 \
    --mavproxy-args "--non-interactive --moddebug=3 --show-errors --state-basedir=${LOG_DIR}" \
    --custom-location=-35.362938,149.165085,584.0805053710938,270 \
    > >(tee "${LOG_DIR}/sim_vehicle.log") 2>&1 < /dev/null &
pids+=("$!")

wait -n "${pids[@]}"
