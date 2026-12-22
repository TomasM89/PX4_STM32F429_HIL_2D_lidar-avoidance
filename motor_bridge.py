#!/usr/bin/env python3
"""
motor_bridge.py -- PX4 HIL_ACTUATOR_CONTROLS -> Gazebo rotor velocities.

Reads HIL_ACTUATOR_CONTROLS over TCP from bridge.py (which is talking to the
STM32 over COM4), converts the four normalised 0..1 motor commands into rotor
angular velocities, and publishes them as actuator_msgs/Actuators on the ROS
topic that ros_gz_bridge forwards into Gazebo.

The scaling matters. PX4's own Gazebo setup for the x500 does NOT map
0..1 straight onto 0..max. It maps onto a band:

    vel = MIN + c * (MAX - MIN)

with SIM_GZ_EC_MIN1 = 150 and SIM_GZ_EC_MAX1 = 1000 rad/s. A plain
c * 1000 under-drives the rotors near hover and the aircraft never lifts.

Every run writes a CSV to /workspace/evidence/ for plotting:

    t_unix, t_rel, m0..m3 (normalised), w0..w3 (rad/s)

    source /opt/ros/jazzy/setup.bash
    python3 /workspace/motor_bridge.py              # 150 .. 1000 rad/s
    python3 /workspace/motor_bridge.py 150 1100     # override min / max

Needs bridge.py running on Windows with its TCP server on 14580.
"""
import csv
import os
import sys
import time

import rclpy
from rclpy.node import Node
from actuator_msgs.msg import Actuators

from pymavlink import mavutil

HOST = 'host.docker.internal'
TCP_PORT = 14580
MOTOR_TOPIC = '/x500_0/command/motor_speed'
NUM_MOTORS = 4

EVIDENCE_DIR = '/workspace/evidence'

# PX4 SIM_GZ_EC_MIN1 / SIM_GZ_EC_MAX1 for the x500.
MIN_ROTOR_VEL = float(sys.argv[1]) if len(sys.argv) > 1 else 150.0
MAX_ROTOR_VEL = float(sys.argv[2]) if len(sys.argv) > 2 else 1000.0

SPAN = MAX_ROTOR_VEL - MIN_ROTOR_VEL


class MotorBridge(Node):
    def __init__(self):
        super().__init__('motor_bridge')
        # default QoS = RELIABLE. parameter_bridge refuses BEST_EFFORT.
        self.pub = self.create_publisher(Actuators, MOTOR_TOPIC, 10)
        print('publishing on %s' % MOTOR_TOPIC)
        print('rotor band  %.0f .. %.0f rad/s' % (MIN_ROTOR_VEL, MAX_ROTOR_VEL))

    def send(self, velocities):
        msg = Actuators()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.velocity = velocities
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MotorBridge()

    os.makedirs(EVIDENCE_DIR, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    csv_path = os.path.join(EVIDENCE_DIR, 'motors_%s.csv' % stamp)
    fh = open(csv_path, 'w', newline='')
    writer = csv.writer(fh)
    writer.writerow(['t_unix', 't_rel',
                     'm0', 'm1', 'm2', 'm3',
                     'w0', 'w1', 'w2', 'w3'])
    print('logging  %s' % csv_path)

    print('connecting TCP %s:%d ...' % (HOST, TCP_PORT))
    mav = mavutil.mavlink_connection('tcp:%s:%d' % (HOST, TCP_PORT))
    print('connected')
    print()

    count = 0
    window = 0
    t0 = None
    t_report = time.time()
    t_idle = time.time()
    t_flush = time.time()

    try:
        while rclpy.ok():
            msg = mav.recv_match(type='HIL_ACTUATOR_CONTROLS',
                                 blocking=True, timeout=1.0)

            if msg is None:
                if time.time() - t_idle > 2.0:
                    print('waiting for HIL_ACTUATOR_CONTROLS ... (is it armed?)')
                    t_idle = time.time()
                continue

            t_idle = now = time.time()
            if t0 is None:
                t0 = now

            controls = list(msg.controls[:NUM_MOTORS])
            vels = []
            for c in controls:
                c = max(0.0, min(1.0, c))
                # Zero stays zero -- a disarmed aircraft must not idle its rotors.
                vels.append(0.0 if c <= 0.0 else MIN_ROTOR_VEL + c * SPAN)

            node.send(vels)

            writer.writerow(['%.4f' % now, '%.4f' % (now - t0)]
                            + ['%.4f' % c for c in controls]
                            + ['%.1f' % v for v in vels])

            count += 1
            window += 1

            if now - t_flush >= 2.0:
                fh.flush()
                t_flush = now

            if now - t_report >= 1.0:
                rate = window / (now - t_report)
                print('ACT %4.0f/s  total %-8d MOT=[%s]  rad/s=[%s]' % (
                    rate, count,
                    ','.join('%.2f' % c for c in controls),
                    ','.join('%.0f' % v for v in vels)))
                window = 0
                t_report = now
    except KeyboardInterrupt:
        pass
    finally:
        fh.close()
        print()
        print('wrote %d rows to %s' % (count, csv_path))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
