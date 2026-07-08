#!/usr/bin/env python2
from __future__ import print_function

import argparse
import math
import sys

import numpy as np
import tf.transformations as tr
from urdf_parser_py.urdf import URDF


LEFT_JOINTS = [
    "left_shoulder_pan_joint",
    "left_shoulder_lift_joint",
    "left_elbow_joint",
    "left_wrist_1_joint",
    "left_wrist_roll_joint",
]
RIGHT_JOINTS = [
    "right_shoulder_pan_joint",
    "right_shoulder_lift_joint",
    "right_elbow_joint",
    "right_wrist_1_joint",
    "right_wrist_roll_joint",
]


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def norm_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def angle_of(v):
    return math.atan2(v[1], v[0])


def rot_err(Ra, Rb):
    R = np.dot(Ra.T, Rb)
    return math.acos(clamp((np.trace(R) - 1.0) * 0.5, -1.0, 1.0))


def fmt_vec(v):
    return "[" + ", ".join("%.12f" % float(x) for x in v) + "]"


def fmt_float(v):
    return "%.12g" % float(v)


class UrdfKinematics(object):
    def __init__(self, urdf_path):
        self.robot = URDF.from_xml_file(urdf_path)
        self.child_to_joint = {j.child: j for j in self.robot.joints}
        self.joint_by_name = {j.name: j for j in self.robot.joints}

    def origin_matrix(self, origin):
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
        if origin is not None:
            xyz = origin.xyz or xyz
            rpy = origin.rpy or rpy
        return tr.concatenate_matrices(
            tr.translation_matrix(xyz),
            tr.euler_matrix(rpy[0], rpy[1], rpy[2], "sxyz"),
        )

    def axis_matrix(self, axis, q):
        a = np.array(axis if axis is not None else [1.0, 0.0, 0.0], dtype=float)
        n = np.linalg.norm(a)
        if n < 1e-14:
            a = np.array([1.0, 0.0, 0.0], dtype=float)
        else:
            a /= n
        return tr.rotation_matrix(q, a)

    def chain(self, root_link, tip_link):
        joints = []
        cur = tip_link
        while cur != root_link:
            joint = self.child_to_joint.get(cur)
            if joint is None:
                raise RuntimeError("no parent joint from %s to %s" % (root_link, cur))
            joints.append(joint)
            cur = joint.parent
        joints.reverse()
        return joints

    def fk_link(self, link, q):
        T = np.eye(4)
        for joint in self.chain("world", link):
            T = np.dot(T, self.origin_matrix(joint.origin))
            if joint.type in ("revolute", "continuous"):
                T = np.dot(T, self.axis_matrix(joint.axis, q.get(joint.name, 0.0)))
            elif joint.type == "prismatic":
                axis = np.array(joint.axis if joint.axis is not None else [1.0, 0.0, 0.0], dtype=float)
                T = np.dot(T, tr.translation_matrix(axis * q.get(joint.name, 0.0)))
        return T

    def fk_joint_origin(self, joint_name, q):
        joint = self.joint_by_name[joint_name]
        T = self.fk_link(joint.parent, q)
        return np.dot(T, self.origin_matrix(joint.origin))

    def joint_axis_world(self, joint_name, q):
        joint = self.joint_by_name[joint_name]
        T = self.fk_joint_origin(joint_name, q)
        axis = np.array(joint.axis if joint.axis is not None else [1.0, 0.0, 0.0], dtype=float)
        axis = np.dot(T[:3, :3], axis)
        return axis / np.linalg.norm(axis)

    def fixed_child_to_tip(self, child_link, tip_link):
        T = np.eye(4)
        for joint in self.chain(child_link, tip_link):
            if joint.type not in ("fixed",):
                raise RuntimeError("non-fixed joint %s in %s -> %s" % (joint.name, child_link, tip_link))
            T = np.dot(T, self.origin_matrix(joint.origin))
        return T


class ArmModel(object):
    def __init__(self, kin, prefix, q_pan, gamma):
        self.kin = kin
        self.prefix = prefix
        self.q_pan = q_pan
        self.gamma = gamma
        self.tip = prefix + "grasp_center"
        self.joints = [
            prefix + "shoulder_pan_joint",
            prefix + "shoulder_lift_joint",
            prefix + "elbow_joint",
            prefix + "wrist_1_joint",
            prefix + "wrist_roll_joint",
        ]
        self.signs = [1.0, 1.0, 1.0]
        self.qbase = {self.joints[0]: q_pan}
        self._derive()

    def qmap(self, q1, q2, q3, qroll):
        return {
            self.joints[0]: self.q_pan,
            self.joints[1]: q1,
            self.joints[2]: q2,
            self.joints[3]: q3,
            self.joints[4]: qroll,
        }

    def q3_from_gamma(self, q1, q2):
        s1, s2, s3 = self.signs
        return (self.gamma - s1 * q1 - s2 * q2) / s3

    def _derive(self):
        q0 = {self.joints[0]: self.q_pan}
        self.O1 = self.kin.fk_joint_origin(self.joints[1], q0)
        self.O2 = self.kin.fk_joint_origin(self.joints[2], q0)
        self.O3 = self.kin.fk_joint_origin(self.joints[3], q0)
        self.OP = self.kin.fk_joint_origin(self.joints[4], q0)
        self.roll_child_link = self.kin.joint_by_name[self.joints[4]].child
        self.roll_axis_local = np.array(self.kin.joint_by_name[self.joints[4]].axis, dtype=float)
        self.roll_axis_local /= np.linalg.norm(self.roll_axis_local)
        self.T_child_E = self.kin.fixed_child_to_tip(self.roll_child_link, self.tip)

        self.axis = self.kin.joint_axis_world(self.joints[1], q0)
        a2 = self.kin.joint_axis_world(self.joints[2], q0)
        a3 = self.kin.joint_axis_world(self.joints[3], q0)
        self.parallel_dots = [float(np.dot(self.axis, a2)), float(np.dot(self.axis, a3))]

        v1 = self.O2[:3, 3] - self.O1[:3, 3]
        v2 = self.O3[:3, 3] - self.O2[:3, 3]
        v3 = self.OP[:3, 3] - self.O3[:3, 3]
        ex = v1 - np.dot(v1, self.axis) * self.axis
        ex /= np.linalg.norm(ex)
        ey = np.cross(self.axis, ex)
        ey /= np.linalg.norm(ey)
        self.ex = ex
        self.ey = ey
        self.ez = self.axis
        self.T_W_Pi = np.eye(4)
        self.T_W_Pi[:3, 0] = ex
        self.T_W_Pi[:3, 1] = ey
        self.T_W_Pi[:3, 2] = self.axis
        self.T_W_Pi[:3, 3] = self.O1[:3, 3]

        self.vs = [
            np.array([np.dot(v1, ex), np.dot(v1, ey)]),
            np.array([np.dot(v2, ex), np.dot(v2, ey)]),
            np.array([np.dot(v3, ex), np.dot(v3, ey)]),
        ]
        self.z_plane = float(np.dot(self.OP[:3, 3] - self.O1[:3, 3], self.ez))
        self.lengths = [float(np.linalg.norm(v)) for v in self.vs]
        a1 = angle_of(self.vs[0])
        a2p = angle_of(self.vs[1])
        a3p = angle_of(self.vs[2])
        self.bias = [norm_angle(a1), norm_angle(a2p - a1), norm_angle(a3p - a2p)]

    def T_P_E(self, qroll):
        R = self.kin.axis_matrix(self.roll_axis_local, qroll)
        return np.dot(R, self.T_child_E)

    def T_W_P_fixed(self):
        q1 = 0.2
        q2 = -0.15
        q3 = self.q3_from_gamma(q1, q2)
        return self.kin.fk_joint_origin(self.joints[4], self.qmap(q1, q2, q3, 0.0))

    def planar_pivot(self, q1, q2):
        q3 = self.q3_from_gamma(q1, q2)
        th1 = self.signs[0] * q1 + self.bias[0]
        th2 = self.signs[1] * q2 + self.bias[1]
        th3 = self.signs[2] * q3 + self.bias[2]
        L1, L2, L3 = self.lengths
        p = L1 * np.array([math.cos(th1), math.sin(th1)])
        p += L2 * np.array([math.cos(th1 + th2), math.sin(th1 + th2)])
        p += L3 * np.array([math.cos(th1 + th2 + th3), math.sin(th1 + th2 + th3)])
        return p

    def fk_pivot_plane(self, q1, q2):
        q3 = self.q3_from_gamma(q1, q2)
        T = self.kin.fk_joint_origin(self.joints[4], self.qmap(q1, q2, q3, 0.0))
        p = T[:3, 3] - self.O1[:3, 3]
        return np.array([np.dot(p, self.ex), np.dot(p, self.ey), np.dot(p, self.ez)])

    def check_planar_model(self):
        tests = [(-0.4, 0.1), (0.0, 0.0), (0.35, -0.25), (-0.2, 0.45), (0.55, -0.4)]
        max_err = 0.0
        for q1, q2 in tests:
            pp = self.planar_pivot(q1, q2)
            pfk = self.fk_pivot_plane(q1, q2)
            err = np.linalg.norm(np.array([pp[0] - pfk[0], pp[1] - pfk[1], self.z_plane - pfk[2]]))
            max_err = max(max_err, err)
        return max_err

    def check_gamma_orientation(self):
        samples = [(-0.4, 0.1), (0.0, 0.0), (0.35, -0.25), (-0.2, 0.45)]
        Rref = None
        max_err = 0.0
        for q1, q2 in samples:
            q3 = self.q3_from_gamma(q1, q2)
            R = self.kin.fk_joint_origin(self.joints[4], self.qmap(q1, q2, q3, 0.0))[:3, :3]
            if Rref is None:
                Rref = R
            else:
                max_err = max(max_err, rot_err(Rref, R))
        return max_err

    def check_roll_model(self):
        q1, q2 = 0.25, -0.35
        q3 = self.q3_from_gamma(q1, q2)
        TWP = self.kin.fk_joint_origin(self.joints[4], self.qmap(q1, q2, q3, 0.0))
        max_pos = 0.0
        max_rot = 0.0
        rows = []
        for qr in [0.0, 0.5, 1.0]:
            T_model = np.dot(TWP, self.T_P_E(qr))
            T_fk = self.kin.fk_link(self.tip, self.qmap(q1, q2, q3, qr))
            pe = np.linalg.norm(T_model[:3, 3] - T_fk[:3, 3])
            re = rot_err(T_model[:3, :3], T_fk[:3, :3])
            max_pos = max(max_pos, pe)
            max_rot = max(max_rot, re)
            rows.append((qr, pe, re))
        return max_pos, max_rot, rows

    def solve_pose(self, target_T, current_qroll=0.0):
        TWP = self.T_W_P_fixed()
        R_rel = np.dot(TWP[:3, :3].T, target_T[:3, :3])
        R_post = self.T_child_E[:3, :3]
        R_delta = np.dot(R_rel, R_post.T)
        axis = self.roll_axis_local
        sin_q = 0.5 * np.dot(axis, np.array([
            R_delta[2, 1] - R_delta[1, 2],
            R_delta[0, 2] - R_delta[2, 0],
            R_delta[1, 0] - R_delta[0, 1],
        ]))
        cos_q = clamp((np.trace(R_delta) - 1.0) * 0.5, -1.0, 1.0)
        qroll_base = math.atan2(sin_q, cos_q)
        k = int(round((current_qroll - qroll_base) / (2.0 * math.pi)))
        qroll = qroll_base + 2.0 * math.pi * k
        if rot_err(self.kin.axis_matrix(axis, qroll)[:3, :3], R_delta) > 2e-7:
            raise RuntimeError("TARGET_ORIENTATION_INCOMPATIBLE_WITH_FIXED_PAN_AND_GAMMA")

        tpe = self.T_P_E(qroll)[:3, 3]
        pP_world = target_T[:3, 3] - np.dot(TWP[:3, :3], tpe)
        rel = pP_world - self.O1[:3, 3]
        pplane = np.array([np.dot(rel, self.ex), np.dot(rel, self.ey), np.dot(rel, self.ez)])
        if abs(pplane[2] - self.z_plane) > 1e-5:
            raise RuntimeError("TARGET_ROLL_PIVOT_OUT_OF_FIXED_PAN_PLANE z=%g expected=%g" % (pplane[2], self.z_plane))

        L1, L2, L3 = self.lengths
        thetaP = self.gamma + self.bias[0] + self.bias[1] + self.bias[2]
        pw = pplane[:2] - L3 * np.array([math.cos(thetaP), math.sin(thetaP)])
        r2 = float(np.dot(pw, pw))
        D = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
        if abs(D) > 1.0 + 1e-12:
            raise RuntimeError("TARGET_OUT_OF_PLANAR_REACH D=%g" % D)
        D = clamp(D, -1.0, 1.0)
        candidates = []
        for branch, sroot in [("elbow_up", 1.0), ("elbow_down", -1.0)]:
            theta2 = math.atan2(sroot * math.sqrt(max(0.0, 1.0 - D * D)), D)
            theta1 = math.atan2(pw[1], pw[0]) - math.atan2(L2 * math.sin(theta2), L1 + L2 * math.cos(theta2))
            q1 = (theta1 - self.bias[0]) / self.signs[0]
            q2 = (theta2 - self.bias[1]) / self.signs[1]
            q3 = self.q3_from_gamma(q1, q2)
            qmap = self.qmap(q1, q2, q3, qroll)
            Tfk = self.kin.fk_link(self.tip, qmap)
            ep = np.linalg.norm(Tfk[:3, 3] - target_T[:3, 3])
            eR = rot_err(target_T[:3, :3], Tfk[:3, :3])
            candidates.append((branch, [self.q_pan, q1, q2, q3, qroll], ep, eR))
        return candidates

    def print_report(self):
        print("\n[%s]" % self.prefix.rstrip("_"))
        print("tip:", self.tip)
        print("q_pan_star:", fmt_float(self.q_pan), "gamma_star:", fmt_float(self.gamma))
        print("common axis world:", fmt_vec(self.axis))
        print("parallel dots lift/elbow lift/wrist1:", self.parallel_dots)
        print("plane origin O_Pi shoulder_lift:", fmt_vec(self.O1[:3, 3]))
        print("plane basis ex:", fmt_vec(self.ex))
        print("plane basis ey:", fmt_vec(self.ey))
        print("plane basis ez:", fmt_vec(self.ez))
        print("z_plane:", fmt_float(self.z_plane))
        print("l1 l2 l3:", [fmt_float(x) for x in self.lengths])
        print("b1 b2 b3:", [fmt_float(x) for x in self.bias])
        print("s1 s2 s3:", self.signs)
        print("roll axis local:", fmt_vec(self.roll_axis_local))
        print("T_child_to_E translation:", fmt_vec(self.T_child_E[:3, 3]))
        print("T_child_to_E rpy:", fmt_vec(tr.euler_from_matrix(self.T_child_E, "sxyz")))
        print("planar_model_max_position_error:", fmt_float(self.check_planar_model()))
        print("fixed_gamma_orientation_max_error_rad:", fmt_float(self.check_gamma_orientation()))
        mp, mr, rows = self.check_roll_model()
        print("roll_offset_model_max_position_error:", fmt_float(mp))
        print("roll_offset_model_max_orientation_error_rad:", fmt_float(mr))
        for qr, pe, re in rows:
            print("  q_roll=%s pos_err=%s rot_err=%s" % (fmt_float(qr), fmt_float(pe), fmt_float(re)))


def load_joint_states():
    try:
        import rospy
        from sensor_msgs.msg import JointState
        rospy.init_node("task_pose_geometric_ik_probe", anonymous=True)
        msg = rospy.wait_for_message("/joint_states", JointState, timeout=2.0)
        return dict(zip(msg.name, msg.position))
    except Exception as exc:
        print("capture_current unavailable:", exc)
        return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", default="/tmp/dual_arm_moveit_check.urdf")
    parser.add_argument("--mode", choices=["probe", "self_test", "capture_current"], default="probe")
    parser.add_argument("--left-pan", type=float, default=math.pi / 2.0)
    parser.add_argument("--right-pan", type=float, default=-math.pi / 2.0)
    parser.add_argument("--left-gamma", type=float, default=0.0)
    parser.add_argument("--right-gamma", type=float, default=0.0)
    args = parser.parse_args()

    kin = UrdfKinematics(args.urdf)
    arms = [
        ArmModel(kin, "left_", args.left_pan, args.left_gamma),
        ArmModel(kin, "right_", args.right_pan, args.right_gamma),
    ]

    for arm in arms:
        arm.print_report()

    invalid = False
    for arm in arms:
        if min(arm.parallel_dots) < 1.0 - 1e-10:
            print("FIXED_PAN_PLANAR_CHAIN_INVALID:", arm.prefix)
            invalid = True
        if arm.check_gamma_orientation() > 1e-8:
            print("FIXED_GAMMA_ORIENTATION_DECOUPLING_INVALID:", arm.prefix)
            invalid = True
        mp, mr, _ = arm.check_roll_model()
        if mp > 1e-8 or mr > 1e-8:
            print("ROLL_OFFSET_TRANSFORM_MODEL_INVALID:", arm.prefix)
            invalid = True
        if arm.check_planar_model() > 1e-8:
            print("PLANAR_PIVOT_MODEL_INVALID:", arm.prefix)
            invalid = True
    if invalid:
        return 2

    if args.mode == "self_test":
        print("\nself_test:")
        for arm, q1, q2, qr in [(arms[0], 0.35, -0.22, 0.4), (arms[1], -0.28, 0.31, -0.55)]:
            q3 = arm.q3_from_gamma(q1, q2)
            target = kin.fk_link(arm.tip, arm.qmap(q1, q2, q3, qr))
            sols = arm.solve_pose(target, current_qroll=qr)
            print("  %s target from q=[%s]" % (arm.prefix, ", ".join(fmt_float(x) for x in [arm.q_pan, q1, q2, q3, qr])))
            for branch, q, ep, eR in sols:
                print("    %s q=[%s] ep=%s eR=%s" % (branch, ", ".join(fmt_float(x) for x in q), fmt_float(ep), fmt_float(eR)))
            ok = any(ep <= 1e-5 and eR <= 2e-4 for _, _, ep, eR in sols)
            if not ok:
                print("SELF_TEST_FAILED:", arm.prefix)
                return 3
        print("SELF_TEST_OK")

    if args.mode == "capture_current":
        js = load_joint_states()
        if js is None:
            return 4
        print("\ncapture_current:")
        for arm in arms:
            qmap = {name: js.get(name, 0.0) for name in arm.joints}
            T = kin.fk_link(arm.tip, qmap)
            quat = tr.quaternion_from_matrix(T)
            q1, q2, q3 = qmap[arm.joints[1]], qmap[arm.joints[2]], qmap[arm.joints[3]]
            gamma = q1 + q2 + q3
            print("  %s:" % arm.prefix.rstrip("_"))
            print("    target_position_world:", fmt_vec(T[:3, 3]))
            print("    target_quaternion_xyzw:", fmt_vec(quat))
            print("    q_pan:", fmt_float(qmap[arm.joints[0]]))
            print("    q1_q2_q3_q_roll:", fmt_vec([q1, q2, q3, qmap[arm.joints[4]]]))
            print("    gamma:", fmt_float(gamma))
    return 0


if __name__ == "__main__":
    sys.exit(main())
