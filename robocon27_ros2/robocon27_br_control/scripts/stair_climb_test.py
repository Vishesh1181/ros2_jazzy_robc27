#!/usr/bin/env python3
"""
4-Group Closed-Loop Stair-Climbing Test for Robocon 2027 (ROS 2 Jazzy + Gazebo Harmonic).
Coordinates in robocon2027_arena.sdf:
  - Spawn: x=3.15, y=0.0, yaw=pi (robot +X points toward -X_world stairs).
  - Stairs:
      Floor : x > 2.70,          z = 0.000 m
      Step 1: x in [2.40, 2.70], z = 0.150 m
      Step 2: x in [2.10, 2.40], z = 0.300 m
      Step 3: x in [1.80, 2.10], z = 0.450 m
      L1    : x < 1.80,          z = 0.580 m
Gait rule (exact geometry, 0 riser collisions):
  - Z_base is tracked analytically by step elevation + lift offsets.
  - Because wheelbase (407.5 mm) > tread (300 mm), Front steps onto Step k+1 while
    MR+Back hold Step k / k-1, then Front+MR jack chassis to +0.270 m above Step k-1
    so MF clears Step k+1 and Back clears Step k simultaneously!
"""
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


def quat_to_rpy(q):
    sinr = 2.0 * (q.w * q.x + q.y * q.z)
    cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


class StairClimbTester(Node):
    def __init__(self):
        super().__init__('stair_climb_tester')
        self.lift_pub = self.create_publisher(Float64MultiArray, '/lift_position_controller/commands', 10)
        self.pod_pub = self.create_publisher(Float64MultiArray, '/pod_drive_controller/commands', 10)
        self.mec_pub = self.create_publisher(TwistStamped, '/mecanum_drive_controller/reference', 10)

        self.joints = {}
        self.pose = None
        self.create_subscription(JointState, '/joint_states', self._on_js, 20)
        self.create_subscription(TFMessage, '/gz_dynamic_poses', self._on_pose, 20)

    def _on_js(self, msg: JointState):
        for n, p in zip(msg.name, msg.position):
            self.joints[n] = p

    def _on_pose(self, msg: TFMessage):
        for tf in msg.transforms:
            if tf.child_frame_id in ('robocon2027', '') or tf.child_frame_id.endswith('/robocon2027'):
                t = tf.transform.translation
                r, p, y = quat_to_rpy(tf.transform.rotation)
                self.pose = (t.x, t.y, t.z, r, p, y)
                break

    def spin_wait(self, sec: float):
        end = time.time() + sec
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)

    def send_lift(self, front: float, back: float, mf: float, mr: float):
        msg = Float64MultiArray()
        msg.data = [float(front), float(back), float(mf), float(mr)]
        self.lift_pub.publish(msg)

    def send_drive(self, vx: float, use_pods: bool = True, use_mecanum: bool = True):
        if use_mecanum:
            tw = TwistStamped()
            tw.header.stamp = self.get_clock().now().to_msg()
            tw.header.frame_id = 'base_footprint'
            tw.twist.linear.x = float(vx)
            self.mec_pub.publish(tw)
        omega = (float(vx) / 0.03398) if use_pods else 0.0
        pm = Float64MultiArray()
        pm.data = [omega] * 8
        self.pod_pub.publish(pm)

    def stop_drive(self):
        self.send_drive(0.0, use_pods=False, use_mecanum=True)

    def ramp_lift(self, start_q, end_q, duration: float = 1.0, steps: int = 20):
        dt = duration / steps
        for i in range(1, steps + 1):
            a = i / steps
            q = [start_q[k] + a * (end_q[k] - start_q[k]) for k in range(4)]
            self.send_lift(*q)
            self.stop_drive()
            self.spin_wait(dt)
        return list(end_q)

    def drive_to_x(self, target_x: float, vx: float = 0.14, use_pods: bool = True, timeout: float = 12.0):
        t0 = time.time()
        while rclpy.ok() and (time.time() - t0) < timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.pose is None:
                continue
            if self.pose[0] <= target_x:
                break
            self.send_drive(vx, use_pods=use_pods, use_mecanum=True)
        self.stop_drive()
        self.spin_wait(0.25)

    def log_state(self, tag: str):
        rclpy.spin_once(self, timeout_sec=0.05)
        x, y, z, r, p, yaw = self.pose if self.pose else (0, 0, 0, 0, 0, 0)
        jf = self.joints.get('front', 0.0)
        jb = self.joints.get('back', 0.0)
        jmf = self.joints.get('mf_pod_lift', 0.0)
        jmr = self.joints.get('mr_pod_lift', 0.0)
        self.get_logger().info(
            f"[{tag}] world=({x:.3f}, {y:.3f}, z={z:.3f}) rpy_deg=({math.degrees(r):.1f}, {math.degrees(p):.1f}, {math.degrees(yaw):.1f}) "
            f"q=[F={jf:+.3f}, B={jb:+.3f}, MF={jmf:+.3f}, MR={jmr:+.3f}]"
        )

    def run_climb(self):
        self.get_logger().info("Waiting for /joint_states and /gz_dynamic_poses...")
        while rclpy.ok() and (self.pose is None or 'front' not in self.joints):
            rclpy.spin_once(self, timeout_sec=0.05)

        q = [0.0, 0.0, 0.0, 0.0]
        self.send_lift(*q)
        self.stop_drive()
        self.spin_wait(0.5)
        self.log_state("START_HOME")

        # ---- 0. Approach Step 1 edge (x=2.70) ----
        self.drive_to_x(2.96, vx=0.18, use_pods=False)
        self.log_state("AT_STEP1_FOOT")

        # ---- 1. Front -> Step 1 (+0.150) ----
        q = self.ramp_lift(q, [0.0, 0.0, -0.035, -0.035], duration=0.6)
        q = self.ramp_lift(q, [0.168, 0.0, -0.035, -0.035], duration=0.8)
        self.drive_to_x(2.85, vx=0.12, use_pods=True)
        q = self.ramp_lift(q, [0.150, 0.0, -0.035, -0.035], duration=0.5)
        self.log_state("FRONT_ON_STEP1")

        # ---- 2. Jack chassis +0.150, advance MF -> Step 1 ----
        q = self.ramp_lift(q, [0.150, 0.0, 0.020, -0.035], duration=0.5)
        q = self.ramp_lift(q, [0.000, -0.150, 0.020, -0.185], duration=1.2)
        self.drive_to_x(2.71, vx=0.12, use_pods=True)
        q = self.ramp_lift(q, [0.000, -0.150, -0.035, -0.185], duration=0.5)
        self.log_state("MF_ON_STEP1")

        # ---- 3. Lift MR -> Step 1 & Front -> Step 2 (+0.300) ----
        q = self.ramp_lift(q, [0.000, -0.150, -0.035, 0.020], duration=0.6)
        q = self.ramp_lift(q, [0.168, -0.150, -0.035, 0.020], duration=0.6)
        self.drive_to_x(2.56, vx=0.11, use_pods=True)
        q = self.ramp_lift(q, [0.150, -0.150, -0.035, -0.035], duration=0.6)
        self.log_state("FRONT_STEP2_MR_STEP1")

        # ---- 4. Front+MR support -> tuck MF & Back, jack base +0.120 (total +0.270), advance cx=2.46 ----
        # At +0.270 above floor: F=+0.030 (on Step2 0.300), MR=-0.155 (on Step1 0.150), MF=+0.020 (0.325>0.300), Back=-0.100 (0.170>0.150)
        q = self.ramp_lift(q, [0.150, -0.110, 0.020, -0.035], duration=0.6)
        q = self.ramp_lift(q, [0.030, -0.100, 0.020, -0.155], duration=1.0)
        self.drive_to_x(2.46, vx=0.11, use_pods=True)
        q = self.ramp_lift(q, [0.030, -0.120, -0.005, -0.155], duration=0.6)
        self.log_state("MF_STEP2_BACK_STEP1")

        # ---- 5. Pull MR -> Step 2 (+0.300) and Front -> Step 3 (+0.450) ----
        # Re-level base to +0.300 (F=0.000 on Step2, MF=-0.035 on Step2, B=-0.150 on Step1, MR=+0.020 clears Step2)
        q = self.ramp_lift(q, [0.000, -0.150, -0.035, 0.020], duration=0.8)
        q = self.ramp_lift(q, [0.168, -0.150, -0.035, 0.020], duration=0.6)
        self.drive_to_x(2.26, vx=0.11, use_pods=True)
        q = self.ramp_lift(q, [0.150, -0.150, -0.035, -0.035], duration=0.6)
        self.log_state("FRONT_STEP3_MR_STEP2")

        # ---- 6. Front+MR support -> tuck MF & Back, jack +0.120 (total +0.420), advance cx=2.16 ----
        q = self.ramp_lift(q, [0.150, -0.110, 0.020, -0.035], duration=0.6)
        q = self.ramp_lift(q, [0.030, -0.100, 0.020, -0.155], duration=1.0)
        self.drive_to_x(2.16, vx=0.11, use_pods=True)
        q = self.ramp_lift(q, [0.030, -0.120, -0.005, -0.155], duration=0.6)
        self.log_state("MF_STEP3_BACK_STEP2")

        # ---- 7. Pull MR -> Step 3 (+0.450) and Front -> L1 (+0.580, +0.130 step!) ----
        q = self.ramp_lift(q, [0.000, -0.150, -0.035, 0.020], duration=0.8)
        q = self.ramp_lift(q, [0.150, -0.150, -0.035, 0.020], duration=0.6)
        self.drive_to_x(1.96, vx=0.11, use_pods=True)
        q = self.ramp_lift(q, [0.130, -0.150, -0.035, -0.035], duration=0.6)
        self.log_state("FRONT_L1_MR_STEP3")

        # ---- 8a. Front+MR support -> tuck MF & Back, jack +0.110 (total +0.560), advance cx=1.85 so MR stays behind L1 (1.80)! ----
        q = self.ramp_lift(q, [0.130, -0.110, 0.020, -0.035], duration=0.6)
        q = self.ramp_lift(q, [0.020, -0.080, 0.020, -0.145], duration=1.0)
        self.drive_to_x(1.85, vx=0.11, use_pods=True)
        # Drop MF onto L1 (+0.580) and Back onto Step 3 (+0.450)
        q = self.ramp_lift(q, [0.020, -0.110, -0.015, -0.145], duration=0.6)
        self.log_state("MF_L1_BACK_STEP3")

        # ---- 8b. Re-level base to L1 (+0.580), lift MR (+0.020 -> +0.635 > L1!), advance cx=1.68, drop MR on L1 ----
        q = self.ramp_lift(q, [0.000, -0.130, -0.035, 0.020], duration=0.8)
        self.drive_to_x(1.68, vx=0.11, use_pods=True)
        q = self.ramp_lift(q, [0.000, -0.130, -0.035, -0.035], duration=0.6)
        self.log_state("MR_ON_L1")

        # ---- 8c. Lift Back (+0.020 -> +0.600 > L1!), advance cx=1.52 onto L1, re-home all 4 on L1 (+0.580) ----
        q = self.ramp_lift(q, [0.000, 0.020, -0.035, -0.035], duration=0.8)
        self.drive_to_x(1.52, vx=0.11, use_pods=True)
        q = self.ramp_lift(q, [0.000, 0.000, -0.035, -0.035], duration=0.5)
        q = self.ramp_lift(q, [0.000, 0.000, 0.000, 0.000], duration=0.5)
        self.log_state("ALL_ON_L1_HOME")


def main():
    rclpy.init()
    node = StairClimbTester()
    try:
        node.run_climb()
    finally:
        node.stop_drive()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
