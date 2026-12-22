"""
gz_hil_bridge.py -- Gazebo -> PX4 hardware-in-the-loop (HIL) sensor bridge.

Runs inside the Docker container. Subscribes to the Gazebo Harmonic IMU,
magnetometer, barometer and GPS topics for the x500 model, converts each
reading from the Gazebo convention (body FLU / world ENU) into the PX4
convention (body FRD / NED), and streams them to the flight controller as
MAVLink HIL_SENSOR and HIL_GPS messages over UDP.

Sensor data flows one way here (Gazebo -> board). The HIL_ACTUATOR_CONTROLS
the board sends back are read only to learn the board clock (see
actuator_reader); motor_bridge.py is what feeds those commands into Gazebo.
"""

import subprocess
import json
import threading
import time
import math

from pymavlink import mavutil


# ============================================================
# Configuration
# ============================================================

# The host runs bridge.py, which relays MAVLink between this container and
# the STM32F429 on COM4. "host.docker.internal" resolves to the Windows host.
WINDOWS_HOST = "host.docker.internal"
WINDOWS_PORT = 14560

# Gazebo sensor topics for the x500 model (one subscription each, below).
IMU_TOPIC = (
    "/world/default/model/x500_0/link/base_link/"
    "sensor/imu_sensor/imu"
)

MAG_TOPIC = (
    "/world/default/model/x500_0/link/base_link/"
    "sensor/magnetometer_sensor/magnetometer"
)

BARO_TOPIC = (
    "/world/default/model/x500_0/link/base_link/"
    "sensor/air_pressure_sensor/air_pressure"
)

GPS_TOPIC = (
    "/world/default/model/x500_0/link/base_link/"
    "sensor/navsat_sensor/navsat"
)


# ============================================================
# Latest sensor values
# ============================================================

# Each callback updates its own global under this lock; the transmission
# loop reads a consistent snapshot of all four.
sensor_lock = threading.Lock()

imu = None
mag = None
baro = None
gps = None

imu_seq = 0          # increments on every new Gazebo IMU sample


# ============================================================
# Read a Gazebo topic as JSON
# ============================================================

def topic_reader(topic, callback):
    """Stream one Gazebo topic via `gz topic -e --json-output` and hand each
    decoded message to `callback`. Runs in its own thread, one per sensor."""

    cmd = [
        "gz", "topic",
        "-e",
        "--json-output",
        "-t", topic
    ]

    print(f"Starting Gazebo subscription:\n  {topic}")

    process = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        bufsize=1
    )

    for line in process.stdout:

        line = line.strip()

        if not line:
            continue

        try:
            message = json.loads(line)
            callback(message)

        except json.JSONDecodeError:
            pass


# ============================================================
# Gazebo callbacks
# ============================================================

def imu_callback(msg):
    """Accelerometer + gyro, converted Gazebo body FLU -> PX4 body FRD.
    Also caches the true body attitude, used to synthesise the mag below."""

    global imu, imu_seq, att_q

    try:
        a = msg["linearAcceleration"]
        g = msg["angularVelocity"]

        # Keep the true attitude. The magnetometer is synthesised from it
        # below, because the Gazebo magnetometer in this release does not
        # rotate correctly with the body.
        _q = msg.get("orientation") or {}
        att_q = (_q.get("w", 1.0), _q.get("x", 0.0),
                 _q.get("y", 0.0), _q.get("z", 0.0))

        # Gazebo body FLU -> PX4 body FRD: keep x, negate y and z.
        converted = {
            "xacc":  a["x"],
            "yacc": -a["y"],
            "zacc": -a["z"],

            "xgyro":  g["x"],
            "ygyro": -g["y"],
            "zgyro": -g["z"],
        }

        with sensor_lock:
            imu = converted
            imu_seq += 1

    except KeyError:
        pass


def mag_callback(msg):
    """Magnetometer. The raw Gazebo reading is NOT used -- see below."""

    global mag

    try:
        field = msg["fieldTesla"]   # read but intentionally discarded (see below)

        # The Gazebo Harmonic magnetometer does not rotate correctly with the
        # body (gazebosim/gz-sim#2460): yawing the airframe does not move its
        # implied heading consistently, so EKF2's heading would disagree with
        # the motion it measures and the inconsistency shows up as estimator
        # error. The raw reading is therefore discarded, and the magnetic
        # field is synthesised instead from the true body attitude (cached in
        # imu_callback) and a fixed earth field, so the compass is exactly
        # consistent with the measured motion.
        #
        # Earth field at the Zurich reference (NED, in Gauss):
        # declination +3.0 deg, inclination 63.0 deg, 48.3 uT total.
        _bn, _be, _bd = 0.2190, 0.0115, 0.4300
        _w, _x, _y, _z = globals().get("att_q", (1.0, 0.0, 0.0, 0.0))

        # Earth field expressed in world ENU (Gazebo world convention).
        _e, _n, _u = _be, _bn, -_bd

        # Rotate the world ENU field into the body FLU frame.
        # This is R(q)^T applied to the field vector (q is body->world).
        _fx = ((1 - 2*(_y*_y + _z*_z)) * _e + (2*(_x*_y + _w*_z)) * _n
               + (2*(_x*_z - _w*_y)) * _u)
        _fy = ((2*(_x*_y - _w*_z)) * _e + (1 - 2*(_x*_x + _z*_z)) * _n
               + (2*(_y*_z + _w*_x)) * _u)
        _fz = ((2*(_x*_z + _w*_y)) * _e + (2*(_y*_z - _w*_x)) * _n
               + (1 - 2*(_x*_x + _y*_y)) * _u)

        # Body FLU -> PX4 body FRD, the same convention as the IMU above.
        converted = {
            "xmag":  _fx,
            "ymag": -_fy,
            "zmag": -_fz,
        }

        with sensor_lock:
            mag = converted

    except KeyError:
        pass


def baro_callback(msg):
    """Barometric pressure, converted from Pa (Gazebo) to hPa (MAVLink)."""

    global baro

    try:
        # Gazebo reports Pa; MAVLink HIL_SENSOR expects hPa.
        pressure_hpa = msg["pressure"] / 100.0

        with sensor_lock:
            baro = pressure_hpa

    except KeyError:
        pass


def gps_callback(msg):
    """NavSat fix + velocity, converted to the integer units HIL_GPS uses."""

    global gps

    try:
        vn = msg["velocityNorth"]
        ve = msg["velocityEast"]

        # Gazebo reports Up positive; PX4 NED wants Down positive.
        vd = -msg["velocityUp"]

        speed = math.sqrt(vn * vn + ve * ve)

        # Course over ground (centidegrees, 0..35999); 65535 = unknown.
        if speed > 0.01:
            course = math.atan2(ve, vn)

            if course < 0:
                course += 2.0 * math.pi

            cog = int(math.degrees(course) * 100.0)

        else:
            cog = 65535

        # HIL_GPS integer units: lat/lon 1e7 deg, alt mm, velocities cm/s.
        converted = {
            "lat": int(msg["latitudeDeg"] * 1e7),
            "lon": int(msg["longitudeDeg"] * 1e7),
            "alt": int(msg["altitude"] * 1000.0),

            "vn": int(vn * 100.0),
            "ve": int(ve * 100.0),
            "vd": int(vd * 100.0),

            "vel": int(speed * 100.0),
            "cog": cog,
        }

        with sensor_lock:
            gps = converted

    except KeyError:
        pass


# ============================================================
# Pressure -> altitude (ISA standard atmosphere)
# ============================================================

def pressure_altitude_m(pressure_hpa):
    """Barometric altitude from pressure, ISA standard atmosphere."""
    return 44330.0 * (1.0 - math.pow(pressure_hpa / 1013.25, 1.0 / 5.255))


# ============================================================
# Start Gazebo topic readers (one thread per sensor)
# ============================================================

threads = [

    threading.Thread(
        target=topic_reader,
        args=(IMU_TOPIC, imu_callback),
        daemon=True
    ),

    threading.Thread(
        target=topic_reader,
        args=(MAG_TOPIC, mag_callback),
        daemon=True
    ),

    threading.Thread(
        target=topic_reader,
        args=(BARO_TOPIC, baro_callback),
        daemon=True
    ),

    threading.Thread(
        target=topic_reader,
        args=(GPS_TOPIC, gps_callback),
        daemon=True
    ),
]

for thread in threads:
    thread.start()


# ============================================================
# MAVLink connection
# ============================================================

print()
print("Opening MAVLink UDP connection...")

mav = mavutil.mavlink_connection(
    f"udpout:{WINDOWS_HOST}:{WINDOWS_PORT}",
    source_system=142,
    source_component=1
)

# Send an initial heartbeat so the host side learns this container's UDP
# endpoint and can route the board's replies back to us.
mav.mav.heartbeat_send(
    mavutil.mavlink.MAV_TYPE_GCS,
    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
    0,
    0,
    0
)

print(
    f"MAVLink output: "
    f"{WINDOWS_HOST}:{WINDOWS_PORT}"
)


# ============================================================
# Count HIL_ACTUATOR_CONTROLS coming back from PX4
# ============================================================

actuator_count = 0
last_actuator = None
board_offset_us = None    # board clock minus ours, learned below
board_offset_at = 0.0     # when it was last learned
actuator_lock = threading.Lock()


def actuator_reader():
    """PX4 -> here. Motor commands, used here only to learn the board clock
    (motor_bridge.py is what feeds them into Gazebo)."""
    global actuator_count, last_actuator

    while True:
        try:
            msg = mav.recv_match(
                type="HIL_ACTUATOR_CONTROLS",
                blocking=True,
                timeout=1.0
            )
        except Exception:
            continue

        if msg is None:
            continue

        # Learn the board clock. PX4 ignores the time field we send on
        # HIL_SENSOR but copies it verbatim for HIL_GPS, so after a board
        # reset our GPS samples would be timestamped in the future and EKF2
        # would discard every one (constant-position mode, no horizontal
        # aiding). We offset the GPS timestamp by this learned difference.
        global board_offset_us, board_offset_at
        if getattr(msg, "time_usec", 0) > 0:
            board_offset_us = msg.time_usec - int(time.monotonic() * 1_000_000)
            board_offset_at = time.monotonic()

        with actuator_lock:
            actuator_count += 1
            last_actuator = list(msg.controls[:4])


threading.Thread(target=actuator_reader, daemon=True).start()


# ============================================================
# Wait for all Gazebo sensors
# ============================================================

print()
print("Waiting for Gazebo sensors...")

while True:

    with sensor_lock:
        ready = (
            imu is not None
            and mag is not None
            and baro is not None
            and gps is not None
        )

    if ready:
        break

    time.sleep(0.1)

print("All Gazebo sensors detected.")
print("Starting HIL_SENSOR + HIL_GPS transmission...")
print()


# ============================================================
# HIL transmission loop
# ============================================================

# HIL_SENSOR.fields_updated bitmask (see PX4 simulator_mavlink.hpp):
#
#   ACCEL      = bits 0,1,2
#   GYRO       = bits 3,4,5
#   MAG        = bits 6,7,8
#   BARO       = bits 9, 11, 12   
#   DIFF_PRESS = bit 10
#
# PX4 checks (fields_updated & BARO) == BARO, so bit 11 (pressure altitude)
# must be set or the barometer is silently discarded.
FIELDS_UPDATED = (
    (1 << 0) | (1 << 1) | (1 << 2)        # accel
    | (1 << 3) | (1 << 4) | (1 << 5)      # gyro
    | (1 << 6) | (1 << 7) | (1 << 8)      # mag
    | (1 << 9)                            # absolute pressure
    | (1 << 11)                           # pressure altitude   <-- was missing
    | (1 << 12)                           # temperature
)

TARGET_HZ = 200.0   # sensor rate; the F429 runs EKF2 comfortably at this rate
PERIOD = 1.0 / TARGET_HZ

last_gps = 0.0
last_print = 0.0
next_tick = time.monotonic()

sensor_tx = 0
last_imu_seq = -1
fresh_samples = 0

try:

    while True:

        now = time.monotonic()
        time_usec = int(now * 1_000_000)

        # Take a consistent snapshot of all four sensors.
        with sensor_lock:
            i = imu.copy()
            m = mag.copy()
            p = baro
            g = gps.copy()
            seq = imu_seq

        # Track how many loops carried a genuinely new IMU sample (vs a
        # resend of the last one) -- reported in the status line.
        if seq != last_imu_seq:
            fresh_samples += 1
            last_imu_seq = seq

        mav.mav.hil_sensor_send(
            time_usec,

            i["xacc"],
            i["yacc"],
            i["zacc"],

            i["xgyro"],
            i["ygyro"],
            i["zgyro"],

            m["xmag"],
            m["ymag"],
            m["zmag"],

            p,                          # absolute pressure [hPa]
            0.0,                        # differential pressure
            pressure_altitude_m(p),     # pressure altitude [m]  <-- was 0.0
            20.0,                       # temperature [deg C]

            FIELDS_UPDATED
        )

        sensor_tx += 1

        # GPS at ~20 Hz, held back until the board clock is known. EKF2
        # latches into constant-position mode if its first GPS samples are
        # stamped in the future, and does not recover when later ones are
        # correct -- hence the board-clock offset applied below.
        if (board_offset_us is not None
                and now - board_offset_at < 0.5
                and now - last_gps >= 0.05):

            # GPS must be stamped on the board clock (see actuator_reader).
            _gps_us = time_usec
            if board_offset_us is not None:
                _gps_us = time_usec + board_offset_us

            mav.mav.hil_gps_send(
                _gps_us,
                3,              # 3D fix
                g["lat"],
                g["lon"],
                g["alt"],
                90,             # eph = 0.90 m
                178,            # epv = 1.78 m
                g["vel"],
                g["vn"],
                g["ve"],
                g["vd"],
                g["cog"],
                10              # satellites visible
            )

            last_gps = now

        # Status line once per second.
        if now - last_print >= 1.0:

            with actuator_lock:
                acts = actuator_count
                last = last_actuator

            motors = ''
            if last is not None:
                motors = ' MOT=[' + ','.join('%.2f' % v for v in last) + ']'

            print(
                f"HIL TX {sensor_tx:4d}Hz (fresh {fresh_samples:3d}) | "
                f"ACC=({i['xacc']:+.3f},{i['yacc']:+.3f},{i['zacc']:+.3f}) "
                f"BARO={p:.2f}hPa alt={pressure_altitude_m(p):+.1f}m "
                f"| ACT RX={acts}{motors}"
            )

            sensor_tx = 0
            fresh_samples = 0
            last_print = now

        # Hold a steady rate without drift (absolute next-tick schedule).
        next_tick += PERIOD
        sleep_for = next_tick - time.monotonic()

        if sleep_for > 0:
            time.sleep(sleep_for)
        else:
            next_tick = time.monotonic()


except KeyboardInterrupt:

    print()
    print("HIL bridge stopped.")
