#!/usr/bin/env python3
"""
avoid_altctl.py - LiDAR obstacle avoidance with the autopilot in the loop
Tomas Mihalik 240056365

Flies the HIL aircraft north along a straight line, detects obstacles with
the 2D LiDAR, and steers around them, logging everything the results
chapter needs.

    python3 avoid_altctl.py --check              verify the rig, fly nothing
    python3 avoid_altctl.py --no-avoid           baseline, avoidance off
    python3 avoid_altctl.py --method rule        rule-based (default)
    python3 avoid_altctl.py --method vfh         VFH+
    python3 avoid_altctl.py --method vfh --alt 5 same, at 5 m

WHY THIS ARCHITECTURE
---------------------
EKF2 on the STM32F429 never fuses a horizontal position source in this
rig, so every PX4 mode that needs position - AUTO.MISSION included - is
unavailable. Attitude and altitude, however, are solid.

So the division of labour is: the autopilot does the fast, safety
critical work in real hardware (rate loops, attitude control, mixing,
motor output), and the guidance layer runs here at 10 Hz and commands it
through the manual control interface, exactly as a pilot would move the
sticks. The board is still flying the aircraft; what moved to the host
is the trajectory.

For the write-up this is worth stating plainly, because it is a
strength rather than a workaround: the replanning is explicitly part of
this project rather than delegated to PX4's navigator, and the hardware
under test is still closing the loop that matters at 250 Hz.

THE TWO AVOIDANCE METHODS
-------------------------
--method rule   Rule-based (if-condition) avoidance. The LiDAR sweep is
                reduced to three sector distances. When the front sector closes inside
                SAFETY_DISTANCE, the lateral target is offset by one
                safety distance toward whichever side reads clearer,
                held for REINSERT_HOLD seconds, then returned to the
                centreline. This is the project's baseline.

--method vfh    Ulrich, I. and Borenstein, J. (1998), "VFH+: Reliable
                Obstacle Avoidance for Fast Mobile Robots", after
                Borenstein and Koren (1991). The whole sweep becomes a
                polar histogram of obstacle density; every return is
                widened by the airframe radius plus a clearance margin;
                directions the aircraft cannot reach at its present
                speed are masked out; the surviving openings are scored
                against the goal, the current heading and the previous
                command, and the cheapest is flown. Output is a
                direction and a speed, not a waypoint.

CONTROL LOOPS, ALL ON THIS SIDE
-------------------------------
    altitude    PD on altitude error            -> throttle stick
    forward     P on forward speed error        -> pitch stick
    lateral     rule: P+D on cross-track error  -> roll stick
                vfh:  P on lateral speed error  -> roll stick
    heading     P on course error               -> yaw stick

Position, velocity and altitude for these loops come from Gazebo's NavSat
sensor, which is an external position reference. That is the same role a
motion capture system plays for indoor flight, and it is the honest way
to describe it: the aircraft is not navigating by its own GNSS here.

SIGNS
-----
MANUAL_CONTROL x is forward, y is right, r is yaw right, z is throttle
0..1000. If the aircraft moves the wrong way on the first flight, use
--invert-pitch or --invert-roll rather than editing the gains; the sign
convention is the thing most likely to differ between PX4 builds.

The LiDAR scan angle increases to PORT, because Gazebo's body frame is
FLU and y points left. A positive bearing is therefore to the left of
the aircraft. Verified on the bench by placing an obstacle due north
with the nose pointing east and reading +90.6 degrees.

SAFETY
------
The run ends, flies the aircraft down and disarms on any of: reaching
the goal, exceeding --timeout, climbing past the altitude limit,
drifting backwards past 5 m, or Ctrl+C. The aircraft is simulated, but a
runaway wastes a bring-up, and bring-up is the expensive part of this
bench.

BRING-UP ORDER THAT WORKS
-------------------------
Gazebo server, spawn, GUI, bridge.py on Windows, sensors, rosbridge,
motors, and only then RESET on the board. After any crash, reset the
WORLD (teleporting the aircraft does not stop it tumbling), then restart
both bridges, then reset the board. Confirm roll, pitch and vertical
velocity are near zero before arming.
"""

import argparse
import csv
import json
import math
import os
import subprocess
import sys
import threading
import time

try:
    from pymavlink import mavutil
except ImportError:
    sys.exit("pymavlink missing:  pip install pymavlink --break-system-packages")

try:
    from avoid import Lidar
except ImportError:
    sys.exit("avoid.py must be in the same folder - it holds the LiDAR reader")


# ==================================================================
# Tuning. Every value here belongs in the method chapter.
# ==================================================================

TARGET_ALT = 3.0           # m, cruise altitude (overridden by --alt)
ALT_MARGIN = 4.0           # m, abort this far above the cruise altitude
CRUISE_SPEED = 2.0         # m/s, forward speed along the leg
SETTLE_SECONDS = 4.0       # s, hold at altitude before moving off

# --- rule-based (if-condition) method -----------------------------
SAFETY_DISTANCE = 8.0      # m, detection threshold and lateral offset
FRONT_HALF_ANGLE = 25.0    # deg, the sector treated as "ahead"
SIDE_NEAR = 20.0           # deg, inner edge of the side sectors
SIDE_FAR = 100.0           # deg, outer edge of the side sectors
SIDE_CLEAR = 12.0          # m, a side sector is clear beyond this
REINSERT_HOLD = 6.0        # s, minimum time between manoeuvres

# --- VFH+ ----------------------------------------------------------
VFH_SECTOR_DEG = 5.0       # histogram resolution, 72 sectors
VFH_WINDOW_M = 16.0        # ignore returns beyond this
VFH_R_UAV = 0.3            # m, half the airframe span
VFH_CLEARANCE = 2.5        # m, margin added when widening obstacles
# Clearance is the headline knob. In the offline check it maps almost
# one to one onto the minimum distance actually flown: 1.5 -> 1.9 m,
# 2.5 -> 2.7 m, 3.5 -> 3.9 m, at the cost of a longer path each time.
VFH_TAU_LOW = 0.25         # below this a sector becomes free
VFH_TAU_HIGH = 0.45        # above this a sector becomes blocked
VFH_S_MAX = 9              # sectors; wider than this counts as a wide opening
VFH_MU_GOAL = 5.0          # cost weight, deviation from the goal bearing
VFH_MU_HEAD = 2.0          # cost weight, deviation from the current heading
VFH_MU_PREV = 2.0          # cost weight, deviation from the last command
VFH_PHI_MAX_DEG = 25.0     # bank angle used for the minimum turn radius
VFH_MANOEUVRE_DEG = 20.0   # a deviation past this counts as a manoeuvre

CONTROL_HZ = 10.0
STICK_HZ = 20.0
SCAN_LOG_PERIOD = 0.5      # s, how often the full sweep is written out

# Altitude: throttle trim is roughly hover. Measured on this bench,
# stick 500 descends at 1.2 m/s and 700 climbs at 2.3 m/s, so hover
# sits near 580. The PD loop only has to correct around that.
THR_TRIM = 580.0
# Getting off the ground and holding a height are different jobs.
# A fixed, generous command does the first; the PD and integral
# only take over once the aircraft is near the target.
THR_CLIMB = 800.0
THR_KP = 45.0
THR_KD = 70.0
# The HIL vertical velocity estimate carries a constant downward
# bias, so the board adds thrust to correct a descent that is not
# happening. An integral term on the true altitude removes it.
THR_KI = 30.0
THR_I_MAX = 8.0
THR_MIN, THR_MAX = 250.0, 850.0

PITCH_KP = 160.0           # per m/s of forward speed error
PITCH_MAX = 260.0

ROLL_KP = 28.0             # per m of cross-track error      (rule)
ROLL_KD = 60.0             # per m/s of lateral velocity     (rule)
ROLL_KV = 130.0            # per m/s of lateral speed error  (vfh)
ROLL_MAX = 300.0

YAW_KP = 8.0               # per degree of course error
YAW_MAX = 200.0

EARTH_M_PER_DEG = 111320.0


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wrap_pi(a):
    """Fold an angle into (-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def ang_diff(a, b):
    """Absolute angular separation, radians."""
    return abs(wrap_pi(a - b))


# ==================================================================
# External position reference, read from Gazebo's NavSat sensor
# ==================================================================

class GazeboPose:
    """
    Position, velocity and altitude from Gazebo, in a local north/east
    frame whose origin is wherever the aircraft started.

    This is the external reference the guidance loops close around. It
    is read from the same sensor the HIL bridge uses, as a long running
    subprocess rather than one call per sample, because a 10 Hz control
    loop cannot afford to spawn a process per reading.
    """

    def __init__(self, topic=None, model="x500_0"):
        self.topic = topic or (
            f"/world/default/model/{model}/link/base_link"
            "/sensor/navsat_sensor/navsat")
        self.lock = threading.Lock()
        self.origin = None
        self.n = self.e = 0.0
        self.alt = 0.0
        self.vn = self.ve = self.vu = 0.0
        self.stamp = 0.0
        self.proc = None
        self.running = False

    def start(self):
        self.proc = subprocess.Popen(
            ["gz", "topic", "-e", "-t", self.topic, "--json-output"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.running = True
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.proc.stdout:
            if not self.running:
                return
            line = line.strip()
            if not line.startswith("{"):
                continue
            try:
                m = json.loads(line)
            except json.JSONDecodeError:
                continue

            lat = m.get("latitudeDeg")
            lon = m.get("longitudeDeg")
            if lat is None or lon is None:
                continue
            alt = m.get("altitude", 0.0)

            with self.lock:
                if self.origin is None:
                    self.origin = (lat, lon, alt)
                lat0, lon0, alt0 = self.origin
                self.n = (lat - lat0) * EARTH_M_PER_DEG
                self.e = ((lon - lon0) * EARTH_M_PER_DEG
                          * math.cos(math.radians(lat0)))
                self.alt = alt - alt0
                self.vn = m.get("velocityNorth", 0.0)
                self.ve = m.get("velocityEast", 0.0)
                self.vu = m.get("velocityUp", 0.0)
                self.stamp = time.monotonic()

    def read(self):
        with self.lock:
            return (self.n, self.e, self.alt,
                    self.vn, self.ve, self.vu, self.stamp)

    def stop(self):
        self.running = False
        if self.proc:
            try:
                self.proc.terminate()
            except Exception:
                pass


# ==================================================================
# The board
# ==================================================================

PX4_MAIN_ALTCTL = 2
PX4_MAIN_STABILIZED = 7
# The board vertical velocity estimate is unusable in this rig, and
# ALTCTL closes its own altitude loop on it, so it fights the host.
# STABILIZED maps the throttle stick straight to thrust and leaves
# attitude and rate control on the board, which is the division of
# labour this project wants: the hardware flies, the host navigates.
PX4_MAIN_MODE = PX4_MAIN_ALTCTL


class Board:
    """
    MAVLink to the autopilot, plus the stick stream it expects.

    PX4 treats a silent ground station as a lost datalink, and the
    manual control input has to arrive continuously or the board falls
    back to a failsafe, so both go out from a background thread for as
    long as this script runs.
    """

    def __init__(self, link, source=180):
        self.mav = mavutil.mavlink_connection(link, source_system=source)
        self.sticks = [0.0, 0.0, 0.0, 0.0]     # pitch, roll, throttle, yaw
        self.armed = False
        self.mode = None
        self.alive = True
        self.roll_deg = self.pitch_deg = self.yaw_deg = float("nan")

    def hello(self, timeout=30):
        # The link is udpout, so the bridge only learns our address once
        # we transmit. Start the stream BEFORE waiting for a heartbeat.
        threading.Thread(target=self._tx, daemon=True).start()
        if not self.mav.wait_heartbeat(timeout=timeout):
            return False
        return True

    def _tx(self):
        period = 1.0 / STICK_HZ
        while self.alive:
            p, r, t, y = self.sticks
            try:
                self.mav.mav.heartbeat_send(6, 8, 0, 0, 0)
                self.mav.mav.manual_control_send(
                    1, int(p), int(r), int(t), int(y), 0)
            except Exception:
                return
            time.sleep(period)

    def request_attitude(self, hz=10.0):
        """Ask PX4 for ATTITUDE so the report can plot roll and pitch."""
        self._cmd(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                  mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE,
                  int(1e6 / hz))

    def pump(self):
        note = None
        while True:
            m = self.mav.recv_match(blocking=False)
            if m is None:
                return note
            t = m.get_type()
            if t == "HEARTBEAT":
                self.armed = bool(m.base_mode & 128)
                self.mode = (m.custom_mode >> 16) & 0xFF
            elif t == "ATTITUDE":
                self.roll_deg = math.degrees(m.roll)
                self.pitch_deg = math.degrees(m.pitch)
                self.yaw_deg = math.degrees(m.yaw)
            elif t == "STATUSTEXT":
                note = m.text

    def _cmd(self, cmd, *params):
        p = list(params) + [0.0] * (7 - len(params))
        self.mav.mav.command_long_send(1, 1, cmd, 0, *p[:7])

    def set_altctl(self):
        self._cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                  mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                  PX4_MAIN_MODE, 0)

    def arm(self, on=True, force=False):
        magic = 21196.0 if (force or not on) else 0.0
        self._cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                  1.0 if on else 0.0, magic)

    def close(self):
        self.alive = False


# ==================================================================
# Perception - the rule-based reduction
# ==================================================================

def sectors(sweep):
    """Nearest return ahead and in each side sector. Bearing + is PORT."""
    front = left = right = math.inf
    for r, b in sweep:
        deg = math.degrees(b)
        a = abs(deg)
        if a <= FRONT_HALF_ANGLE:
            front = min(front, r)
        if SIDE_NEAR <= a <= SIDE_FAR:
            if deg > 0:
                left = min(left, r)
            else:
                right = min(right, r)
    return front, left, right


def choose_side(left, right):
    """-1 for port, +1 for starboard, 0 for nowhere to go."""
    left_clear = left > SIDE_CLEAR
    right_clear = right > SIDE_CLEAR
    if left_clear and right_clear:
        return -1 if left >= right else 1
    if left_clear:
        return -1
    if right_clear:
        return 1
    if max(left, right) > SAFETY_DISTANCE:
        return -1 if left >= right else 1
    return 0


# ==================================================================
# Perception - VFH+
# ==================================================================

class VFHPlus:
    """
    Polar histogram steering, after Ulrich and Borenstein (1998).

    One call to decide() turns a LiDAR sweep into a direction to fly and
    a speed to fly it at. Bearings are in the body frame, radians,
    positive to PORT, which is the convention the Gazebo LiDAR uses.

    The binary histogram is kept between calls, because the two
    thresholds only mean anything if the previous state survives: a
    sector whose density sits between them holds whatever it was, which
    is what stops it flickering when a range hovers at the limit.
    """

    def __init__(self, sector_deg=VFH_SECTOR_DEG, window=VFH_WINDOW_M,
                 r_uav=VFH_R_UAV, clearance=VFH_CLEARANCE,
                 tau_low=VFH_TAU_LOW, tau_high=VFH_TAU_HIGH,
                 s_max=VFH_S_MAX, mu_goal=VFH_MU_GOAL,
                 mu_head=VFH_MU_HEAD, mu_prev=VFH_MU_PREV):
        self.sector_deg = sector_deg
        self.n = int(round(360.0 / sector_deg))
        self.window = window
        self.r_safe = r_uav + clearance
        self.tau_low = tau_low
        self.tau_high = tau_high
        self.s_max = s_max
        self.mu_goal = mu_goal
        self.mu_head = mu_head
        self.mu_prev = mu_prev

        self.binary = [False] * self.n
        self.density = [0.0] * self.n
        self.masked = [False] * self.n
        self.prev_dir = 0.0
        self.blocked_count = 0
        self.turn_radius = 0.0

    # -- geometry helpers -----------------------------------------
    def _index(self, bearing):
        deg = (math.degrees(bearing) + 360.0) % 360.0
        return int(deg / self.sector_deg) % self.n

    def _centre(self, k):
        deg = k * self.sector_deg + self.sector_deg * 0.5
        return math.radians(deg if deg <= 180.0 else deg - 360.0)

    # -- step 1 and 2: density, widened, thresholded ---------------
    def _histogram(self, sweep):
        dens = [0.0] * self.n
        for r, b in sweep:
            if not math.isfinite(r) or r >= self.window:
                continue
            r = max(r, 0.05)
            m = max(0.0, 1.0 - r / self.window) ** 2
            if r <= self.r_safe:
                gamma = math.pi * 0.5
            else:
                gamma = math.asin(self.r_safe / r)
            k = self._index(b - gamma)
            k_end = self._index(b + gamma)
            while True:
                dens[k] += m
                if k == k_end:
                    break
                k = (k + 1) % self.n

        peak = max(dens)
        if peak > 0.0:
            dens = [d / peak for d in dens]
        self.density = dens

        for k in range(self.n):
            if dens[k] > self.tau_high:
                self.binary[k] = True
            elif dens[k] < self.tau_low:
                self.binary[k] = False
        self.blocked_count = sum(1 for v in self.binary if v)

    # -- step 3: mask the directions the airframe cannot take ------
    def _mask(self, sweep, speed):
        """
        At speed v and bank limit phi, the tightest turn the aircraft can
        fly has radius v^2 / (g tan phi). Trace that circle to port and
        to starboard: an obstacle inside either one blocks every
        direction beyond it on that side, however clear the direction
        itself looks. This is the + in VFH+.
        """
        g = 9.80665
        phi = math.radians(VFH_PHI_MAX_DEG)
        r_turn = max(0.8, (speed * speed) / (g * math.tan(phi)))
        self.turn_radius = r_turn

        phi_l, phi_r = math.pi, -math.pi
        for r, b in sweep:
            if not math.isfinite(r) or r >= self.window:
                continue
            ox = r * math.cos(b)            # forward
            oy = r * math.sin(b)            # port
            d_port = math.hypot(ox, oy - r_turn)
            d_stbd = math.hypot(ox, oy + r_turn)
            if d_port < r_turn + self.r_safe and 0.0 <= b < phi_l:
                phi_l = b
            if d_stbd < r_turn + self.r_safe and phi_r < b <= 0.0:
                phi_r = b

        eps = 1e-9
        self.masked = [
            self.binary[k]
            or not (phi_r - eps <= self._centre(k) <= phi_l + eps)
            for k in range(self.n)]
        return phi_l, phi_r

    # -- step 4: group the free sectors into openings --------------
    def _openings(self):
        free = [k for k in range(self.n) if not self.masked[k]]
        if not free:
            return []
        free_set = set(free)
        seen = set()
        groups = []
        for k in free:
            if k in seen:
                continue
            start = k
            while ((start - 1) % self.n) in free_set \
                    and ((start - 1) % self.n) != k:
                start = (start - 1) % self.n
            g = []
            j = start
            while j in free_set and j not in seen:
                seen.add(j)
                g.append(j)
                j = (j + 1) % self.n
            groups.append(g)
        return groups

    # -- step 5 and 6: candidates, cost, speed ---------------------
    def decide(self, sweep, speed, goal_bearing):
        """
        Returns (direction, speed_scale) or (None, 0.0) when every
        direction is blocked.
        """
        self._histogram(sweep)
        self._mask(sweep, speed)
        groups = self._openings()
        if not groups:
            return None, 0.0

        half = math.radians(self.s_max * self.sector_deg * 0.5)
        cands = []
        for g in groups:
            if len(g) >= self.s_max:
                cands.append(wrap_pi(self._centre(g[0]) + half))
                cands.append(wrap_pi(self._centre(g[-1]) - half))
                if not self.masked[self._index(goal_bearing)]:
                    cands.append(goal_bearing)
            else:
                cands.append(self._centre(g[len(g) // 2]))

        def cost(c):
            return (self.mu_goal * ang_diff(c, goal_bearing)
                    + self.mu_head * ang_diff(c, 0.0)
                    + self.mu_prev * ang_diff(c, self.prev_dir))

        best = min(cands, key=cost)
        self.prev_dir = best

        # Slow into clutter and into turns. A quadrotor that holds
        # 2 m/s into a closing gap arrives with no time to decide.
        k_best = self._index(best)
        span = max(1, int(10.0 / self.sector_deg))
        h_front = max(self.density[(k_best + d) % self.n]
                      for d in range(-span, span + 1))
        v = clamp(1.0 - 1.2 * h_front, 0.25, 1.0)
        v *= clamp(1.0 - abs(best) / math.radians(90.0), 0.4, 1.0)
        return best, v


# ==================================================================
# The flight
# ==================================================================

def fly(b, lidar, pose, a, vfh):
    log = open(a.log, "w", newline="")
    w = csv.writer(log)
    w.writerow(["t_s", "pos_n", "pos_e", "alt_m", "vel_n", "vel_e",
                "yaw_deg", "front_m", "left_m", "right_m",
                "target_e", "phase", "manoeuvres", "stick_pitch",
                "stick_roll", "stick_thr", "avoid_on",
                "roll_deg", "pitch_deg", "yaw_board_deg",
                "cmd_dir_deg", "v_cmd", "method"])

    scan_path = a.log.replace(".csv", "_scan.csv")
    scan_log = open(scan_path, "w", newline="")
    sw = csv.writer(scan_log)
    sw.writerow(["t_s", "bearing_deg", "range_m"])
    last_scan = 0.0

    target_e = 0.0
    alt_i = 0.0
    manoeuvres = 0
    last_manoeuvre = -1e9
    min_front = math.inf
    phase = "CLIMB"
    settle_until = 0.0
    outcome = "timeout"
    cmd_dir = 0.0
    v_cmd = 0.0
    was_deviating = False
    t0 = time.monotonic()
    period = 1.0 / CONTROL_HZ
    last_print = 0.0

    pitch_sign = -1.0 if a.invert_pitch else 1.0
    roll_sign = -1.0 if a.invert_roll else 1.0

    if a.no_avoid:
        label = "OFF (baseline)"
    elif a.method == "vfh":
        label = "ON - VFH+"
    else:
        label = "ON - rule-based"

    print(f"\ngoal {a.goal:.0f} m north at {a.alt:.1f} m, avoidance {label}")
    if a.method == "vfh" and not a.no_avoid:
        print(f"VFH+  {vfh.n} sectors of {vfh.sector_deg:.0f} deg, "
              f"window {vfh.window:.0f} m, clearance {vfh.r_safe:.1f} m")
        print(f"      weights  goal {vfh.mu_goal:.1f}  "
              f"heading {vfh.mu_head:.1f}  previous {vfh.mu_prev:.1f}")
    else:
        print(f"safety distance {SAFETY_DISTANCE:.1f} m, "
              f"lateral offset {SAFETY_DISTANCE:.1f} m")
    print(f"logging to {a.log}")
    print(f"scan log   {scan_path}\n")

    try:
        while True:
            now = time.monotonic()
            t = now - t0
            if t > a.timeout:
                break

            note = b.pump()
            if note and "Fail" not in note:
                print(f"  PX4: {note}")

            n, e, alt, vn, ve, vu, stamp = pose.read()
            if now - stamp > 1.0:
                print("  lost the Gazebo position reference")
                outcome = "no position"
                break

            if alt > a.alt_limit:
                print(f"  ABORT: climbed to {alt:.1f} m")
                outcome = "altitude abort"
                break

            if n < -5.0:
                print(f"  ABORT: drifting backwards, N={n:.1f} m")
                outcome = "backwards abort"
                break

            sweep, age = lidar.sweep()
            front, left, right = sectors(sweep)
            if math.isfinite(front):
                min_front = min(min_front, front)
                if front < 0.8:
                    print(f"\n  COLLISION: {front:.2f} m ahead at t={t:.1f}s")
                    outcome = "collision"
                    break

            # --- climb, settle, then cruise -------------------------
            # Going straight from CLIMB to CRUISE while still rising
            # pitched the aircraft over on the first 3 m attempt: the
            # altitude and speed loops fought each other. SETTLE gives
            # the altitude loop four seconds on its own.
            if phase == "CLIMB":
                # Exit on altitude alone. Also requiring a low climb
                # rate deadlocked: the fixed climb throttle never lets
                # the rate fall, so it climbed past the target.
                if alt > a.alt - 0.8:
                    phase = "SETTLE"
                    settle_until = now + SETTLE_SECONDS
                speed_target = 0.0
            elif phase == "SETTLE":
                speed_target = 0.0
                if now > settle_until:
                    phase = "CRUISE"
            else:
                speed_target = CRUISE_SPEED

            flying = phase not in ("CLIMB", "SETTLE")
            use_vfh = flying and not a.no_avoid and a.method == "vfh"

            # --- the avoidance decision -----------------------------
            if use_vfh:
                # The yaw loop holds the nose north, so a body bearing
                # and a world course differ only by the small yaw error
                # the loop is already correcting.
                goal_bearing = -math.atan2(0.0 - e, max(a.goal - n, 0.1))
                direction, vscale = vfh.decide(
                    sweep, math.hypot(vn, ve), goal_bearing)
                if direction is None:
                    print("\n  BLOCKED in every direction - holding")
                    cmd_dir, v_cmd = 0.0, 0.0
                    speed_target = 0.0
                else:
                    cmd_dir = direction
                    v_cmd = CRUISE_SPEED * vscale
                    dev = ang_diff(direction, goal_bearing)
                    if dev > math.radians(VFH_MANOEUVRE_DEG):
                        if not was_deviating:
                            manoeuvres += 1
                            was_deviating = True
                            side = "port" if direction > 0 else "starboard"
                            print(f"\n  t={t:5.1f}  VFH+ steering {side} "
                                  f"{math.degrees(direction):+.0f} deg, "
                                  f"{v_cmd:.1f} m/s  (manoeuvre {manoeuvres})")
                            print(f"           front {front:.1f} m, "
                                  f"{vfh.blocked_count} of {vfh.n} sectors "
                                  f"blocked, turn radius "
                                  f"{vfh.turn_radius:.1f} m")
                        phase = "AVOID"
                    else:
                        if was_deviating:
                            print(f"  t={t:5.1f}  clear, tracking the goal")
                        was_deviating = False
                        phase = "CRUISE"
                target_e = e - 6.0 * math.sin(cmd_dir)

            elif flying and not a.no_avoid:
                if front < SAFETY_DISTANCE and now - last_manoeuvre > REINSERT_HOLD:
                    side = choose_side(left, right)
                    if side == 0:
                        print("\n  BLOCKED in every direction - holding")
                        speed_target = 0.0
                    else:
                        target_e = clamp(
                            target_e + side * SAFETY_DISTANCE,
                            -SAFETY_DISTANCE * 1.5,
                            SAFETY_DISTANCE * 1.5)
                        manoeuvres += 1
                        last_manoeuvre = now
                        name = "port" if side < 0 else "starboard"
                        print(f"\n  t={t:5.1f}  obstacle {front:.1f} m ahead."
                              f"  left {left:.1f}  right {right:.1f}")
                        print(f"           shifting {name} to E={target_e:+.1f}"
                              f"  (manoeuvre {manoeuvres})")
                        phase = "AVOID"
                elif (phase == "AVOID"
                      and now - last_manoeuvre > REINSERT_HOLD
                      and front > SAFETY_DISTANCE * 1.2):
                    target_e = 0.0
                    phase = "CRUISE"
                    print(f"  t={t:5.1f}  clear, returning to the line")

            if n >= a.goal:
                outcome = "reached"
                break

            # --- the loops ------------------------------------------
            alt_err = a.alt - alt
            # Anti-windup: integrate only near the target. During
            # the climb the error is large for several seconds, and
            # an integrator that charges there must discharge through
            # an overshoot on arrival.
            if abs(alt_err) < 1.5:
                alt_i = clamp(alt_i + alt_err * period,
                              -THR_I_MAX, THR_I_MAX)
            if phase == "CLIMB":
                thr = THR_CLIMB
            else:
                thr = (THR_TRIM + THR_KP * alt_err + THR_KD * (-vu)
                       + THR_KI * alt_i)
            thr = clamp(thr, THR_MIN, THR_MAX)

            if use_vfh and phase != "CLIMB":
                # VFH+ gives a direction and a speed, so both horizontal
                # axes are flown as velocity errors.
                vdes_n = v_cmd * math.cos(cmd_dir)
                vdes_e = -v_cmd * math.sin(cmd_dir)
                pitch = pitch_sign * PITCH_KP * (vdes_n - vn)
                roll = roll_sign * ROLL_KV * (vdes_e - ve)
            else:
                pitch = pitch_sign * PITCH_KP * (speed_target - vn)
                roll = roll_sign * (ROLL_KP * (target_e - e)
                                    + ROLL_KD * (-ve))

            pitch = clamp(pitch, -PITCH_MAX, PITCH_MAX)
            roll = clamp(roll, -ROLL_MAX, ROLL_MAX)

            # Hold the nose north. The guidance splits its commands
            # into north (pitch) and east (roll), which only holds while
            # the body axes stay aligned with the world. Pointing the
            # nose along the velocity vector rotated those axes during a
            # lateral manoeuvre, and the aircraft wandered off course.
            yaw_deg = b.yaw_deg if not math.isnan(b.yaw_deg) else 0.0
            yaw = clamp(-YAW_KP * yaw_deg, -YAW_MAX, YAW_MAX)

            b.sticks = [pitch, roll, thr, yaw]

            w.writerow([f"{t:.2f}", f"{n:.2f}", f"{e:.2f}", f"{alt:.2f}",
                        f"{vn:.2f}", f"{ve:.2f}", f"{yaw_deg:.1f}",
                        f"{front:.2f}" if math.isfinite(front) else "",
                        f"{left:.2f}" if math.isfinite(left) else "",
                        f"{right:.2f}" if math.isfinite(right) else "",
                        f"{target_e:.1f}", phase, manoeuvres,
                        f"{pitch:.0f}", f"{roll:.0f}", f"{thr:.0f}",
                        0 if a.no_avoid else 1,
                        f"{b.roll_deg:.2f}", f"{b.pitch_deg:.2f}",
                        f"{b.yaw_deg:.2f}",
                        f"{math.degrees(cmd_dir):.1f}", f"{v_cmd:.2f}",
                        "none" if a.no_avoid else a.method])

            if now - last_scan >= SCAN_LOG_PERIOD:
                last_scan = now
                for _r, _b in sweep:
                    if math.isfinite(_r):
                        sw.writerow([f"{t:.2f}",
                                     f"{math.degrees(_b):.2f}",
                                     f"{_r:.3f}"])

            if t - last_print >= 1.0:
                last_print = t
                fs = f"{front:5.1f}" if math.isfinite(front) else "   --"
                extra = (f"  dir={math.degrees(cmd_dir):+5.0f}"
                         if use_vfh else f"  tgtE={target_e:+5.1f}")
                print(f"  t={t:5.1f}  N={n:+6.1f} E={e:+6.1f} alt={alt:4.1f}"
                      f"  v={vn:+4.1f}  front {fs}{extra}  {phase}")

            time.sleep(max(0.0, period - (time.monotonic() - now)))

    except KeyboardInterrupt:
        print("\n  stopped by hand")
        outcome = "interrupted"

    log.close()
    scan_log.close()

    print("\n" + "=" * 62)
    print(f"outcome              {outcome}")
    print(f"method               "
          f"{'none' if a.no_avoid else a.method}")
    print(f"time                 {time.monotonic() - t0:.1f} s")
    print(f"distance north       {pose.read()[0]:.1f} m")
    print(f"manoeuvres           {manoeuvres}")
    print("closest approach     "
          f"{min_front:.2f} m" if math.isfinite(min_front) else "n/a")
    print("=" * 62)
    print(f"log:  {a.log}")
    print(f"scan: {scan_path}")
    return outcome


def land(b, pose):
    """
    Fly the aircraft down against a sinking altitude target.

    Cutting the throttle at height drops it, it tumbles, and EKF2 latches
    a rolled attitude that blocks the next arm until someone presses
    RESET. Flying the descent costs ninety seconds and saves a bring-up.
    """
    print("\nlanding ...")
    period = 0.1
    n, e, alt, vn, ve, vu, _ = pose.read()
    target = alt
    t0 = time.monotonic()

    while time.monotonic() - t0 < 90.0:
        n, e, alt, vn, ve, vu, _ = pose.read()
        target = max(-0.5, target - 1.0 * period)
        thr = THR_TRIM + THR_KP * (target - alt) + THR_KD * (-vu)
        b.sticks = [0.0, 0.0, clamp(thr, THR_MIN, THR_MAX), 0.0]
        if alt < 0.3:
            break
        time.sleep(period)

    b.sticks = [0.0, 0.0, 0.0, 0.0]
    time.sleep(1.5)
    b.arm(False, force=True)
    time.sleep(0.5)
    print(f"disarmed at {pose.read()[2]:.2f} m")


def main():
    ap = argparse.ArgumentParser(
        description="LiDAR obstacle avoidance with the autopilot in the loop")
    ap.add_argument("--link", default="udpout:host.docker.internal:14560")
    ap.add_argument("--method", choices=("rule", "vfh"), default="rule",
                    help="rule = rule-based if-condition (default), vfh = VFH+")
    ap.add_argument("--alt", type=float, default=TARGET_ALT,
                    help=f"cruise altitude in metres ({TARGET_ALT:.0f})")
    ap.add_argument("--goal", type=float, default=35.0,
                    help="metres north to travel (35)")
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--no-avoid", action="store_true",
                    help="baseline run with avoidance disabled")
    ap.add_argument("--check", action="store_true",
                    help="verify the rig and exit without arming")
    ap.add_argument("--invert-pitch", action="store_true")
    ap.add_argument("--invert-roll", action="store_true")
    ap.add_argument("--evidence", default="evidence")
    a = ap.parse_args()

    a.alt_limit = a.alt + ALT_MARGIN

    os.makedirs(a.evidence, exist_ok=True)
    if a.no_avoid:
        tag = "altctl_baseline"
    elif a.method == "vfh":
        tag = "altctl_avoid_vfh"
    else:
        tag = "altctl_avoid"
    a.log = os.path.join(a.evidence,
                         f"{tag}_{time.strftime('%Y%m%d_%H%M%S')}.csv")

    lidar = Lidar()
    if not lidar.start():
        return 2

    pose = GazeboPose()
    pose.start()

    b = Board(a.link)
    print(f"MAVLink: {a.link}")
    print("waiting for the autopilot ...")
    if not b.hello():
        print("  no heartbeat - is bridge.py running on Windows?")
        lidar.stop(); pose.stop()
        return 2
    print("  connected")
    b.request_attitude()

    print("waiting for the position reference ...")
    for _ in range(100):
        if pose.read()[6] > 0.0:
            break
        time.sleep(0.1)
    if pose.read()[6] == 0.0:
        print("  no NavSat data - is Gazebo running with the drone spawned?")
        lidar.stop(); pose.stop(); b.close()
        return 2

    sweep, age = lidar.sweep()
    front, left, right = sectors(sweep)
    n, e, alt, vn, ve, vu, _ = pose.read()
    print("\nEverything is connected.")
    print(f"  position  N={n:+.2f} E={e:+.2f} alt={alt:+.2f}")
    print(f"  scan      front {front:.1f}  left {left:.1f}  right {right:.1f}")
    print(f"  goal      N=+{a.goal:.0f}   cruise {a.alt:.1f} m "
          f"(abort above {a.alt_limit:.1f} m)")
    print(f"  method    {'none' if a.no_avoid else a.method}")

    if a.check:
        for _ in range(24):
            b.pump()
            if not math.isnan(b.roll_deg):
                break
            time.sleep(0.25)
        print(f"  attitude  roll {b.roll_deg:+.1f}  pitch {b.pitch_deg:+.1f}"
              f"  yaw {b.yaw_deg:+.1f}   (roll and pitch must be near zero)")
        lidar.stop(); pose.stop(); b.close()
        return 0

    print("\nselecting altitude mode ...")
    b.sticks = [0.0, 0.0, 0.0, 0.0]        # throttle DOWN: PX4 will not
    time.sleep(5.0)                        # arm with the stick raised
    for attempt in range(10):
        b.set_altctl()
        for _ in range(8):
            b.pump()
            if b.mode == PX4_MAIN_MODE:
                break
            time.sleep(0.25)
        if b.mode == PX4_MAIN_MODE:
            break
        print(f"  mode {b.mode}, asking for ALTCTL again")
    print(f"  mode {b.mode} (2 = ALTCTL)")

    # Preflight gate. Every flip in this rig has started from arming
    # an aircraft that was not level, so refuse rather than waste a
    # bring-up and another crash.
    for _ in range(24):
        b.pump()
        if not math.isnan(b.roll_deg):
            break
        time.sleep(0.25)
    sweep, _age = lidar.sweep()
    front_now, _l, _r = sectors(sweep)
    if (math.isnan(b.roll_deg) or abs(b.roll_deg) > 5.0
            or abs(b.pitch_deg) > 8.0):
        print(f"  REFUSING to arm: roll {b.roll_deg:+.1f} "
              f"pitch {b.pitch_deg:+.1f} - not level.")
        print("  Re-place it, wait 60 s, then try again.")
        lidar.stop(); pose.stop(); b.close()
        return 1
    if front_now < 5.0:
        print(f"  REFUSING to arm: LiDAR sees {front_now:.2f} m ahead")
        print("  The aircraft is tipped or off the start line.")
        lidar.stop(); pose.stop(); b.close()
        return 1
    print(f"  preflight ok: roll {b.roll_deg:+.1f} "
          f"pitch {b.pitch_deg:+.1f}  front {front_now:.1f} m")

    print("arming ...")
    # PX4 sometimes refuses the first request shortly after a reset or a
    # previous disarm, then accepts the same request moments later, so
    # ask repeatedly rather than giving up on one attempt.
    for attempt in range(6):
        b.arm(True)
        for _ in range(16):
            b.pump()
            if b.armed:
                break
            time.sleep(0.25)
        if b.armed:
            break
        print(f"  attempt {attempt + 1}: not armed yet")
    if not b.armed:
        print("  the board will not arm. Throttle must be down and the")
        print("  board needs attitude and altitude; check with --check.")
        print("  If --check shows roll near +/-150, reset the WORLD, then")
        print("  the bridges, then press RESET on the board.")
        lidar.stop(); pose.stop(); b.close()
        return 1
    print("  armed")

    vfh = VFHPlus()
    outcome = "error"
    try:
        outcome = fly(b, lidar, pose, a, vfh)
    finally:
        land(b, pose)
        lidar.stop()
        pose.stop()
        b.close()

    return 0 if outcome == "reached" else 1


if __name__ == "__main__":
    sys.exit(main())
