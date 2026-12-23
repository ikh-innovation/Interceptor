#!/bin/bash
# Gazebo Iris + ArduCopter SITL for the interceptor, using the hus_net world,
# model and parameters. The ROS asset adapter is not started: it would bind
# the same link and send its own commands.
#
# The flight controller is then tcp:127.0.0.1:5760 (instance 0).
#
#   ./src/tests/sitl_gazebo.sh
#   python3 src/tests/sitl_velocity.py
#   python3 src/run.py --sitl
#
# Stop with Ctrl-C. Gazebo and the iris autopilot stop with this script.
# sitl_gazebo_chase.py also closes both when the pass ends, so the next
# run can open them again.

set -u

INSTANCE="${1:-0}"
HUS_NET="${HUS_NET_DIR:-$HOME/Desktop/hus_net}"
ARDUPILOT_HOME="${ARDUPILOT_HOME:-$HOME/ardupilot}"
GZ_WS="${GZ_WS:-$HOME/gz_ws}"
SIM_VEHICLE="$ARDUPILOT_HOME/Tools/autotest/sim_vehicle.py"
PARAM_FILE="$ARDUPILOT_HOME/Tools/autotest/default_params/gazebo-iris.parm"
SWARM_PARAM="$HUS_NET/src/hus_net_bringup/config/swarm_uav.parm"
BASE_MODEL="$HUS_NET/src/hus_net_sim/models/iris_uav_01/model.sdf"
WORLD="$HUS_NET/src/hus_net_sim/worlds/swarm_runway.sdf"
DATUM="$HUS_NET/src/hus_net_bringup/config/mission_datum.yaml"

FDM_PORT_IN=$((9002 + INSTANCE * 10))
FDM_PORT_OUT=$((9003 + INSTANCE * 10))
TCP_PORT=$((5760 + INSTANCE * 10))
ASSET_ID="uav_$(printf '%02d' $((INSTANCE + 1)))"
WORK="${WASP_SITL_WORK:-/tmp/interceptor-sitl}"
mkdir -p "$WORK"

export SDF_PATH="$HUS_NET/src/hus_net_sim/models:$GZ_WS/src/ardupilot_gazebo/models:${SDF_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$HUS_NET/src/hus_net_sim/models:$GZ_WS/src/ardupilot_gazebo/models:$GZ_WS/src/ardupilot_gazebo/worlds:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$GZ_WS/src/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export IGN_GAZEBO_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH"
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$GZ_SIM_SYSTEM_PLUGIN_PATH"
export SITL_RITW_TERMINAL="sh -c"

fail() { echo "[sitl] $*" >&2; exit 1; }

[ -f "$SIM_VEHICLE" ] || fail "sim_vehicle.py not found at $SIM_VEHICLE"
[ -f "$BASE_MODEL" ] || fail "iris model not found at $BASE_MODEL"
[ -f "$WORLD" ] || fail "world not found at $WORLD"
[ -f "$GZ_WS/src/ardupilot_gazebo/build/libArduPilotPlugin.so" ] \
    || fail "ArduPilot Gazebo plugin is not built under $GZ_WS"

if ss -ltn "sport = :$TCP_PORT" 2>/dev/null | grep -q ":$TCP_PORT"; then
    fail "tcp:$TCP_PORT is already open. Stop that SITL, or connect to it with --sitl tcp:127.0.0.1:$TCP_PORT"
fi

STARTED_GZ=0
GZ_PID=""
SITL_PID=""

remove_model() {
    ign service -s /world/swarm_runway/remove \
        --reqtype ignition.msgs.Entity \
        --reptype ignition.msgs.Boolean \
        --timeout 1000 \
        --req "name: \"${ASSET_ID}\", type: MODEL" >/dev/null 2>&1 || true
}

cleanup() {
    echo ""
    echo "[sitl] stopping the iris autopilot and Gazebo"
    if [ -n "$SITL_PID" ]; then
        # sim_vehicle is the child. Killing only the subshell leaves arducopter.
        pkill -TERM -P "$SITL_PID" 2>/dev/null || true
        kill -TERM "$SITL_PID" 2>/dev/null || true
        wait "$SITL_PID" 2>/dev/null || true
    fi
    pkill -TERM -f "gazebo-iri[s].parm" 2>/dev/null || true
    remove_model
    if [ -n "${GZ_PID:-}" ]; then
        pkill -TERM -P "$GZ_PID" 2>/dev/null || true
        kill -TERM "$GZ_PID" 2>/dev/null || true
        wait "$GZ_PID" 2>/dev/null || true
    fi
    rm -f "$WORK/sitl.pid" "$WORK/gazebo.pid"
}
trap cleanup EXIT INT TERM

if ! pgrep -u "$USER" -f "ign gazebo|gz sim" >/dev/null; then
    if [ -z "${DISPLAY:-}" ]; then
        echo "[sitl] no DISPLAY, starting Gazebo without a window"
        GZ_ARGS=(-s -r)
    else
        GZ_ARGS=(-r)
    fi
    echo "[sitl] starting Gazebo ($WORLD)"
    ign gazebo -v 4 "${GZ_ARGS[@]}" "$WORLD" > "$WORK/gz_sim.log" 2>&1 &
    GZ_PID=$!
    echo "$GZ_PID" > "$WORK/gazebo.pid"
    STARTED_GZ=1
else
    echo "[sitl] using the Gazebo already running"
fi

echo "[sitl] waiting for the swarm_runway world"
ready=0
for _ in $(seq 1 60); do
    if ign service -l 2>/dev/null | grep -q "/world/swarm_runway/create"; then
        ready=1
        break
    fi
    if [ "$STARTED_GZ" = 1 ] && ! kill -0 "$GZ_PID" 2>/dev/null; then
        fail "Gazebo exited. See $WORK/gz_sim.log"
    fi
    sleep 1
done
[ "$ready" = 1 ] || fail "Gazebo did not open /world/swarm_runway/create. See $WORK/gz_sim.log"

remove_model
echo "[sitl] spawning $ASSET_ID (FDM $FDM_PORT_IN/$FDM_PORT_OUT)"
INSTANCE_SDF=$(sed \
    -e "s/<fdm_port_in>9002<\\/fdm_port_in>/<fdm_port_in>${FDM_PORT_IN}<\\/fdm_port_in>/g" \
    -e "s/<fdm_port_out>9003<\\/fdm_port_out>/<fdm_port_out>${FDM_PORT_OUT}<\\/fdm_port_out>/g" \
    -e "s|/model/uav_01/|/model/${ASSET_ID}/|g" \
    "$BASE_MODEL")
ESCAPED_SDF=$(printf '%s' "$INSTANCE_SDF" | sed 's/\\/\\\\/g; s/"/\\"/g' | tr '\n' ' ')
ign service -s /world/swarm_runway/create \
    --reqtype ignition.msgs.EntityFactory \
    --reptype ignition.msgs.Boolean \
    --timeout 8000 \
    --req "sdf: \"${ESCAPED_SDF}\", name: \"${ASSET_ID}\", pose: {position: {x: 0, y: 0, z: 0.15}}" \
    > "$WORK/spawn.log" 2>&1 \
    || fail "spawn failed. Is the world swarm_runway? See $WORK/spawn.log"

SITL_LOCATION=$(python3 -c 'import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))["/**"]["ros__parameters"]["datum"]
print("%r,%r,%r,0" % (d["latitude_deg"], d["longitude_deg"], d["altitude_m"]))' "$DATUM")

echo "[sitl] starting ArduCopter (home $SITL_LOCATION)"
(
    cd "$WORK"
    python3 "$SIM_VEHICLE" \
        -v ArduCopter \
        -f gazebo-iris \
        --model JSON \
        -N \
        --no-mavproxy \
        --no-rebuild \
        --add-param-file="$PARAM_FILE" \
        --add-param-file="$SWARM_PARAM" \
        -I "$INSTANCE" \
        --sysid $((INSTANCE + 1)) \
        --custom-location="$SITL_LOCATION"
) > "$WORK/arducopter.log" 2>&1 &
SITL_PID=$!
echo "$SITL_PID" > "$WORK/sitl.pid"

echo "[sitl] waiting for tcp:$TCP_PORT"
ready=0
for _ in $(seq 1 90); do
    if ! kill -0 "$SITL_PID" 2>/dev/null; then
        fail "ArduCopter exited. See $WORK/arducopter.log"
    fi
    if ss -ltn "sport = :$TCP_PORT" 2>/dev/null | grep -q ":$TCP_PORT"; then
        ready=1
        break
    fi
    sleep 1
done
[ "$ready" = 1 ] || fail "SITL did not open tcp:$TCP_PORT. See $WORK/arducopter.log"

echo "[sitl] ready  tcp:127.0.0.1:$TCP_PORT"
echo "[sitl]   python3 src/tests/sitl_velocity.py"
echo "[sitl]   python3 src/run.py --sitl tcp:127.0.0.1:$TCP_PORT"
echo "[sitl] logs  $WORK"
wait "$SITL_PID"
