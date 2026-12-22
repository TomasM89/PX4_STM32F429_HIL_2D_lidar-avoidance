#!/bin/bash
# sim.sh -- bring up the Gazebo side of the HIL bench.
#
# Run each part in its own container window so you can see when one dies.
# The physics server dying silently (leaving only the GUI) cost us an
# evening, so they are deliberately NOT backgrounded.
#
#   bash /workspace/sim.sh worlds            # what scenery is available
#   bash /workspace/sim.sh server [world]    # window 1  physics (start first)
#   bash /workspace/sim.sh spawn             # once, after the server is up
#   bash /workspace/sim.sh gui               # window 2  viewer
#   bash /workspace/sim.sh sensors           # window 3  Gazebo -> PX4
#   bash /workspace/sim.sh rosbridge         # window 4  ROS -> Gazebo
#   bash /workspace/sim.sh motors            # window 5  PX4 -> ROS
#   bash /workspace/sim.sh check             # status, any window
#   bash /workspace/sim.sh kill              # stop everything Gazebo/ROS side
#
# The world defaults to "default" (empty grey ground plane). Any other world
# is copied to _active.sdf with its world renamed to "default", so that the
# sensor topic paths the bridges expect keep working unchanged.
#
#   bash /workspace/sim.sh server lawn       # grass and sky
#   bash /workspace/sim.sh server windy      # wind already configured
#
# bridge.py and telemetry_log.py run on Windows, not here.

GZ_DIR=/workspace/PX4-Autopilot/Tools/simulation/gz
WORLDS=$GZ_DIR/worlds
ACTIVE=$WORLDS/_active.sdf
MODEL=$GZ_DIR/models/x500_lidar_2d/model.sdf
NAME=x500_0
MOTOR_TOPIC=/$NAME/command/motor_speed
EVIDENCE=/workspace/evidence

export GZ_SIM_RESOURCE_PATH=$GZ_DIR/models:$WORLDS

mkdir -p "$EVIDENCE"

case "$1" in

worlds)
    echo "available worlds:"
    for f in "$WORLDS"/*.sdf; do
        b=$(basename "$f" .sdf)
        [ "$b" = "_active" ] && continue
        printf '   %s\n' "$b"
    done
    echo
    echo "use:  bash /workspace/sim.sh server <name>"
    ;;

server)
    PICK=${2:-default}
    SRC=$WORLDS/$PICK.sdf
    if [ ! -f "$SRC" ]; then
        echo "no such world: $SRC"
        echo "try: bash /workspace/sim.sh worlds"
        exit 1
    fi
    # Rename the world to "default" so the sensor topic paths stay the same.
    sed -E "s/<world([^>]*)name=['\"][^'\"]*['\"]/<world\1name='default'/" \
        "$SRC" > "$ACTIVE"
    echo "physics server  world=$PICK  (served as 'default')"
    echo "leave this window open -- if it exits, the simulation is dead"
    echo
    exec gz sim -r -s -v4 "$ACTIVE"
    ;;

gui)
    exec gz sim -g
    ;;

spawn)
    echo "spawning $NAME from $MODEL"
    gz service -s /world/default/create \
        --reqtype gz.msgs.EntityFactory \
        --reptype gz.msgs.Boolean \
        --timeout 5000 \
        --req "sdf_filename: \"$MODEL\", name: \"$NAME\", pose: {position: {x: 0, y: 0, z: 0.25}}"
    echo
    echo "motor topic should now be $MOTOR_TOPIC"
    ;;

sensors)
    source /opt/jupyter_venv/bin/activate
    exec python -u /workspace/gz_hil_bridge.py 2>&1 \
        | tee "$EVIDENCE/sensors_$(date +%Y%m%d_%H%M%S).log"
    ;;

rosbridge)
    source /opt/ros/jazzy/setup.bash
    exec ros2 run ros_gz_bridge parameter_bridge \
        "$MOTOR_TOPIC@actuator_msgs/msg/Actuators]gz.msgs.Actuators"
    ;;

motors)
    source /opt/ros/jazzy/setup.bash
    shift                       # any remaining args are min / max rad/s
    exec python3 -u /workspace/motor_bridge.py "$@"
    ;;

wind)
    # Set a constant wind in the running world. Usage:
    #   bash /workspace/sim.sh wind 4 0 0      # 4 m/s toward +x (north)
    X=${2:-0}; Y=${3:-0}; Z=${4:-0}
    echo "setting wind to ($X, $Y, $Z) m/s"
    gz topic -t /world/default/wind -m gz.msgs.Wind \
        -p "linear_velocity: {x: $X, y: $Y, z: $Z}, enable_wind: true"
    echo
    echo "if that is refused, this world has no wind system:"
    echo "  bash /workspace/sim.sh server windy"
    ;;

check)
    echo "=== processes ==="
    ps aux | grep -E "gz sim|parameter_bridge|motor_bridge|gz_hil_bridge" \
           | grep -v grep
    echo
    echo "=== $MOTOR_TOPIC ==="
    echo "want: exactly 1 publisher, 4 subscribers"
    gz topic -i -t "$MOTOR_TOPIC"
    echo
    echo "=== model topics ==="
    gz topic -l | grep "$NAME"
    ;;

kill)
    pkill -f parameter_bridge
    pkill -f motor_bridge
    pkill -f gz_hil_bridge
    pkill -f "gz sim"
    sleep 1
    pkill -9 -f "gz sim"
    sleep 1
    echo "remaining:"
    ps aux | grep -E "gz sim|parameter_bridge|motor_bridge|gz_hil_bridge" \
           | grep -v grep
    ;;

*)
    echo "usage: bash /workspace/sim.sh {worlds|server [world]|spawn|gui|sensors|rosbridge|motors|wind|check|kill}"
    echo
    echo "bring-up order:"
    echo "   1  server [world]  (own window, keep it visible)"
    echo "   2  spawn           (once)"
    echo "   3  gui             (own window)"
    echo "   -- start bridge.py on Windows now --"
    echo "   4  sensors         (own window)"
    echo "   5  rosbridge       (own window)"
    echo "   6  motors          (own window)"
    echo "   7  check           -> 1 publisher, 4 subscribers"
    ;;
esac
