#!/usr/bin/env python3
"""
Lab 3 - Autonomous Pick-and-Place Action Server  (matched to arm_grip URDF)
===========================================================================

Action  : /pick_and_place                 (pick_place_interface/action/PickAndPlace)
Publish : /arm_controller/joint_trajectory (trajectory_msgs/JointTrajectory)
Subscr. : /joint_states                    (sensor_msgs/JointState)

State machine (feedback.status):
    0 = moving to object   -> IK(pick_pose), publish, wait until FK(current) is close
    1 = gripping           -> close gripper, distance = 0
    2 = moving the object  -> IK(drop_pose), publish, wait until FK(current) is close
    3 = dropping           -> open gripper, distance = 0
    done                   -> result.success = True

---------------------------------------------------------------------------
Kinematic model - taken directly from the URDF (metres / radians)
---------------------------------------------------------------------------
    joint1 : origin z 0.071 above world, axis z  (yaw)          limit +-3.14
    joint2 : origin z 0.100 above joint1, axis y (pitch)        limit +-1.57
             L2 = 0.128 along +x of joint2 frame
    joint3 : at x 0.128, axis y                                 limit +-1.57
             L3 = 0.070 along +z of joint3 frame  (L3 is perpendicular to L2!)
    joint4 : at z 0.070, axis y                                 limit +-1.57
             end effector = 0.110 along +x of joint4 frame (finger base = tip)

Zero pose (all q = 0): L1 up, L2 horizontal forward, L3 straight up,
gripper horizontal forward -> tip at (0.238, 0, 0.241).
Positive q2/q3/q4 (rotation about +y) pitch the link forward / DOWN.

Forward kinematics = product of the URDF transforms (base -> tip):
    T = Tz(0.071) Rz(q1) Tz(0.100) Ry(q2) Tx(0.128) Ry(q3) Tz(0.070) Ry(q4) Tx(0.110)

In the arm's vertical plane (r = horizontal reach, z = height):
    phi = q2 + q3 + q4                (gripper angle below horizontal)
    r = 0.128 cos q2 + 0.070 sin(q2+q3) + 0.110 cos phi
    z = 0.171 - 0.128 sin q2 + 0.070 cos(q2+q3) - 0.110 sin phi
    x = r cos q1,  y = r sin q1

Equivalent standard DH table:
    i | a_i   | alpha_i | d_i   | theta_i
    1 | 0     | -pi/2   | 0.171 | q1
    2 | 0.128 | 0       | 0     | q2
    3 | 0.070 | 0       | 0     | q3 - pi/2
    4 | 0.110 | 0       | 0     | q4 + pi/2
(the -pi/2 / +pi/2 shifts come from L3 being built along z instead of x.)

Inverse kinematics (geometric decomposition):
    1. q1 = atan2(y, x),  r = sqrt(x^2 + y^2)
    2. choose gripper pitch phi (below horizontal)
    3. wrist (joint4) point relative to joint2, with z flipped so that
       "down" is positive (matches the +y rotation direction):
           rw = r - 0.110 cos phi
           zd = (0.171 - z) - 0.110 sin phi
    4. 2-link planar IK with a = q2 and b = q3 - pi/2:
           cos b = (rw^2 + zd^2 - L2^2 - L3^2) / (2 L2 L3),   b = +-acos(...)
           a = atan2(zd, rw) - atan2(L3 sin b, L2 + L3 cos b)
           q2 = a,  q3 = b + pi/2
    5. q4 = phi - q2 - q3
    With the +-1.57 limit on joint3, b is in [-pi, 0] (L3 bends upward
    relative to L2), so in practice only the b < 0 branch is used.
    The node tries the preferred pitch first and then nearby pitches until a
    solution is inside the joint limits and clear of the table and base box.
"""
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from pick_place_interface.action import PickAndPlace


# Feedback status codes (from PickAndPlace.action)
MOVING_TO_OBJECT = 0
GRIPPING = 1
MOVING_OBJECT = 2
DROPPING = 3


class GoalCanceled(Exception):
    """The client canceled the goal."""


class GoalFailed(Exception):
    """The goal cannot be completed (unreachable, timeout, no joint states...)."""


# =============================================================================
# Pure kinematics (no ROS) - easy to unit-test: IK(FK(q)) == q
# =============================================================================
class ArmKinematics:
    def __init__(self, base_h=0.071, l1=0.100, l2=0.128, l3=0.070, l_ee=0.110,
                 lower=(-3.14, -1.57, -1.57, -1.57),
                 upper=(3.14, 1.57, 1.57, 1.57),
                 base_half_size=0.05):
        self.base_h = base_h
        self.l1 = l1
        self.l2 = l2
        self.l3 = l3
        self.l_ee = l_ee
        self.z_j2 = base_h + l1          # height of joint2 above the working plane
        self.lower = list(lower)         # URDF joint limits
        self.upper = list(upper)
        self.base_half = base_half_size  # base_link is a 0.10 x 0.10 x 0.071 box

    # ---------------------------------------------------------------- helpers
    @staticmethod
    def _rz(t):
        c, s = math.cos(t), math.sin(t)
        return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])

    @staticmethod
    def _ry(t):
        c, s = math.cos(t), math.sin(t)
        return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]])

    @staticmethod
    def _trans(x=0.0, y=0.0, z=0.0):
        t = np.eye(4)
        t[0, 3], t[1, 3], t[2, 3] = x, y, z
        return t

    # --------------------------------------------------------------------- FK
    def fk_frames(self, q):
        """Transforms of joint2, joint3, joint4 and the tip (same chain as the URDF)."""
        q1, q2, q3, q4 = q
        T = self._trans(z=self.base_h) @ self._rz(q1) @ self._trans(z=self.l1)
        T_j2 = T
        T = T @ self._ry(q2) @ self._trans(x=self.l2)
        T_j3 = T
        T = T @ self._ry(q3) @ self._trans(z=self.l3)
        T_j4 = T
        T = T @ self._ry(q4) @ self._trans(x=self.l_ee)
        return T_j2, T_j3, T_j4, T

    def fk(self, q):
        """URDF joint angles -> tip position (x, y, z)."""
        T = self.fk_frames(q)[-1]
        return float(T[0, 3]), float(T[1, 3]), float(T[2, 3])

    # --------------------------------------------------------------------- IK
    def ik_fixed_pitch(self, x, y, z, phi, branch=-1, q1_hint=0.0):
        """IK for gripper pitch phi (rad below horizontal). Returns (q1..q4) or None."""
        r = math.hypot(x, y)
        q1 = math.atan2(y, x) if r > 1e-6 else q1_hint

        rw = r - self.l_ee * math.cos(phi)
        zd = (self.z_j2 - z) - self.l_ee * math.sin(phi)     # down is positive

        cb = (rw * rw + zd * zd - self.l2 ** 2 - self.l3 ** 2) / (2.0 * self.l2 * self.l3)
        if cb < -1.0 or cb > 1.0:
            return None                                       # wrist point out of reach
        b = branch * math.acos(cb)
        a = math.atan2(zd, rw) - math.atan2(self.l3 * math.sin(b), self.l2 + self.l3 * math.cos(b))

        q2 = a
        q3 = b + math.pi / 2.0
        q4 = phi - q2 - q3
        q = [q1, q2, q3, q4]
        return tuple(math.atan2(math.sin(v), math.cos(v)) for v in q)   # wrap to [-pi, pi]

    def is_valid(self, q, min_z=0.005):
        for v, lo, hi in zip(q, self.lower, self.upper):
            if v < lo or v > hi:
                return False
        for T in self.fk_frames(q)[1:]:                       # joint3, joint4, tip
            px, py, pz = T[0, 3], T[1, 3], T[2, 3]
            if pz < min_z:                                    # below the table
                return False
            if abs(px) < self.base_half and abs(py) < self.base_half and pz < self.base_h:
                return False                                  # inside the base box
        return True

    def ik(self, x, y, z, preferred_pitch, q1_hint=0.0, step=math.radians(0.25),
           pitch_min=-math.pi / 2.0, pitch_max=3.0 * math.pi / 4.0):
        """
        Full IK: try the preferred pitch first, then pitch +/- k*step.
        Returns ((q1..q4), pitch) or (None, None).
        """
        offsets = [0.0]
        k = 1
        while k * step <= math.pi:
            offsets += [k * step, -k * step]
            k += 1
        for d in offsets:
            phi = preferred_pitch + d
            if phi < pitch_min or phi > pitch_max:
                continue
            for branch in (-1, 1):
                q = self.ik_fixed_pitch(x, y, z, phi, branch, q1_hint)
                if q is not None and self.is_valid(q):
                    return q, phi
        return None, None


# =============================================================================
# ROS 2 action server
# =============================================================================
class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')

        # ------------------------------------------------------- parameters
        self.declare_parameter('arm_joints', ['joint1', 'joint2', 'joint3', 'joint4'])
        self.declare_parameter('gripper_joints', ['gripper_left_joint', 'gripper_right_joint'])
        # both fingers open with a positive value (right finger axis is already -y in the URDF)
        self.declare_parameter('gripper_signs', [1.0, 1.0])
        self.declare_parameter('joint_lower', [-3.14, -1.57, -1.57, -1.57])   # from URDF
        self.declare_parameter('joint_upper', [3.14, 1.57, 1.57, 1.57])
        self.declare_parameter('gripper_open', 0.022)
        self.declare_parameter('gripper_closed', 0.002)
        self.declare_parameter('preferred_pitch_deg', 45.0)     # gripper angle below horizontal
        self.declare_parameter('tolerance_m', 0.01)
        self.declare_parameter('max_joint_speed', 0.8)          # rad/s, sets trajectory duration
        self.declare_parameter('min_move_time', 1.5)            # s
        self.declare_parameter('move_timeout', 15.0)            # s
        self.declare_parameter('gripper_time', 1.5)             # s
        self.declare_parameter('feedback_rate', 10.0)           # Hz

        gp = lambda n: self.get_parameter(n).value
        self.arm_joints = list(gp('arm_joints'))
        self.gripper_joints = list(gp('gripper_joints'))
        self.gripper_signs = [float(s) for s in gp('gripper_signs')]
        self.gripper_open = float(gp('gripper_open'))
        self.gripper_closed = float(gp('gripper_closed'))
        self.preferred_pitch = math.radians(float(gp('preferred_pitch_deg')))
        self.tolerance_m = float(gp('tolerance_m'))
        self.max_joint_speed = float(gp('max_joint_speed'))
        self.min_move_time = float(gp('min_move_time'))
        self.move_timeout = float(gp('move_timeout'))
        self.gripper_time = float(gp('gripper_time'))
        self.period = 1.0 / float(gp('feedback_rate'))

        self.kin = ArmKinematics(lower=gp('joint_lower'), upper=gp('joint_upper'))

        # ------------------------------------------------------------ state
        self._lock = threading.Lock()
        self.current_joints = {}
        self.have_joint_states = False
        self.gripper_cmd = self.gripper_open
        self._goal_lock = threading.Lock()
        self._busy = False

        self.cb_group = ReentrantCallbackGroup()

        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_cb, 10, callback_group=self.cb_group)

        self._action_server = ActionServer(
            self, PickAndPlace, '/pick_and_place',
            execute_callback=self.execute_cb,
            goal_callback=self.goal_cb,
            cancel_callback=self.cancel_cb,
            callback_group=self.cb_group)

        self.get_logger().info('pick_and_place_server ready on /pick_and_place')

    # ================================================================ helpers
    def joint_state_cb(self, msg: JointState):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self.current_joints[name] = pos
            if all(j in self.current_joints for j in self.arm_joints):
                self.have_joint_states = True

    def current_arm_q(self):
        with self._lock:
            return [self.current_joints.get(j, 0.0) for j in self.arm_joints]

    def current_ee_pos(self):
        return self.kin.fk(self.current_arm_q())

    @staticmethod
    def dist_3d(a, b):
        return math.sqrt(sum((ai - bi) ** 2 for ai, bi in zip(a, b)))

    def publish_traj(self, q_arm, gripper_pos, duration_s):
        msg = JointTrajectory()
        msg.joint_names = self.arm_joints + self.gripper_joints
        pt = JointTrajectoryPoint()
        pt.positions = [float(a) for a in q_arm] + \
                       [float(s * gripper_pos) for s in self.gripper_signs]
        sec = int(duration_s)
        pt.time_from_start = Duration(sec=sec, nanosec=int((duration_s - sec) * 1e9))
        msg.points.append(pt)
        self.traj_pub.publish(msg)

    def send_feedback(self, goal_handle, status, distance_m):
        fb = PickAndPlace.Feedback()
        fb.status = status
        fb.distance = int(round(distance_m * 1000.0))     # mm
        goal_handle.publish_feedback(fb)

    def check_cancel(self, goal_handle):
        if goal_handle.is_cancel_requested:
            # hold the arm where it is
            self.publish_traj(self.current_arm_q(), self.gripper_cmd, 0.5)
            raise GoalCanceled()

    def wait_for_joint_states(self, goal_handle, timeout=5.0):
        t0 = time.time()
        while not self.have_joint_states:
            self.check_cancel(goal_handle)
            if time.time() - t0 > timeout:
                raise GoalFailed('No /joint_states received - is the controller running?')
            time.sleep(0.1)

    def solve_ik(self, point, label):
        q1_hint = self.current_arm_q()[0]
        q, pitch = self.kin.ik(point[0], point[1], point[2], self.preferred_pitch, q1_hint)
        if q is None:
            raise GoalFailed(
                f'{label} ({point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f}) is unreachable')
        check = self.kin.fk(q)
        self.get_logger().info(
            f'{label}: IK q = [{", ".join(f"{a:+.3f}" for a in q)}] rad, '
            f'gripper {math.degrees(pitch):.0f} deg below horizontal, '
            f'FK check error = {self.dist_3d(check, point) * 1000:.2f} mm')
        return list(q)

    # ============================================================ phases
    def move_phase(self, goal_handle, target_xyz, q_target, status):
        """Status 0 / 2: send IK solution and wait until FK(current) reaches target."""
        q_now = self.current_arm_q()
        max_dq = max(abs(a - b) for a, b in zip(q_target, q_now))
        duration = max(self.min_move_time, max_dq / self.max_joint_speed)
        self.publish_traj(q_target, self.gripper_cmd, duration)

        t0 = time.time()
        while rclpy.ok():
            self.check_cancel(goal_handle)
            d = self.dist_3d(self.current_ee_pos(), target_xyz)
            self.send_feedback(goal_handle, status, d)
            if d <= self.tolerance_m:
                return
            if time.time() - t0 > duration + self.move_timeout:
                raise GoalFailed(f'Timeout in status {status}, still {d * 1000:.0f} mm from target')
            time.sleep(self.period)
        raise GoalCanceled()

    def gripper_phase(self, goal_handle, q_hold, gripper_pos, status):
        """Status 1 / 3: open or close the gripper while holding the arm still."""
        self.gripper_cmd = gripper_pos
        self.publish_traj(q_hold, gripper_pos, self.gripper_time * 0.7)

        t0 = time.time()
        while rclpy.ok():
            self.check_cancel(goal_handle)
            self.send_feedback(goal_handle, status, 0.0)
            elapsed = time.time() - t0
            with self._lock:
                g = self.current_joints.get(self.gripper_joints[0])
            # done when the finger reached its command, or after gripper_time
            # (when closing on an object the finger stops early, so time is the fallback)
            if elapsed > 0.5 and g is not None and \
                    abs(g - gripper_pos * self.gripper_signs[0]) < 0.002:
                return
            if elapsed >= self.gripper_time:
                return
            time.sleep(self.period)
        raise GoalCanceled()

    # ================================================================ action
    def goal_cb(self, goal_request):
        with self._goal_lock:
            if self._busy:
                self.get_logger().warn('Rejecting goal: another pick-and-place is running')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def cancel_cb(self, goal_handle):
        self.get_logger().info('Cancel requested')
        return CancelResponse.ACCEPT

    def execute_cb(self, goal_handle):
        res = PickAndPlace.Result()
        p = goal_handle.request.pick_pose.position
        d = goal_handle.request.drop_pose.position
        pick = (p.x, p.y, p.z)
        drop = (d.x, d.y, d.z)
        self.get_logger().info(f'New goal: pick {pick} -> drop {drop}')

        try:
            self.wait_for_joint_states(goal_handle)

            # Solve both IKs up front: abort before moving if either is unreachable
            q_pick = self.solve_ik(pick, 'pick_pose')
            q_drop = self.solve_ik(drop, 'drop_pose')

            # make sure the gripper is open before approaching the object
            self.gripper_cmd = self.gripper_open

            # status 0 - moving to object
            self.move_phase(goal_handle, pick, q_pick, MOVING_TO_OBJECT)
            # status 1 - gripping
            self.gripper_phase(goal_handle, q_pick, self.gripper_closed, GRIPPING)
            # status 2 - moving the object
            self.move_phase(goal_handle, drop, q_drop, MOVING_OBJECT)
            # status 3 - dropping
            self.gripper_phase(goal_handle, q_drop, self.gripper_open, DROPPING)

            goal_handle.succeed()
            res.success = True
            self.get_logger().info('Pick-and-place finished successfully')

        except GoalCanceled:
            goal_handle.canceled()
            res.success = False
            self.get_logger().warn('Goal canceled')

        except GoalFailed as e:
            goal_handle.abort()
            res.success = False
            self.get_logger().error(f'Goal aborted: {e}')

        finally:
            with self._goal_lock:
                self._busy = False

        return res


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()