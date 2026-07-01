#include <le_dual_arm_screw_control/task_pose_geometric_ik.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/conversions.h>
#include <moveit_msgs/DisplayTrajectory.h>
#include <sensor_msgs/JointState.h>
#include <tf2_eigen/tf2_eigen.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace le_dual_arm_screw_control
{
namespace
{
constexpr double kEps = 1e-12;

double clamp(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}

std::string vec(const Eigen::Vector3d& v)
{
  std::ostringstream ss;
  ss.setf(std::ios::fixed);
  ss.precision(12);
  ss << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
  return ss.str();
}

std::string quatString(const Eigen::Quaterniond& q)
{
  std::ostringstream ss;
  ss.setf(std::ios::fixed);
  ss.precision(12);
  ss << "[" << q.x() << ", " << q.y() << ", " << q.z() << ", " << q.w() << "]";
  return ss.str();
}

std::string doubleList(const std::vector<double>& values)
{
  std::ostringstream ss;
  ss.setf(std::ios::fixed);
  ss.precision(12);
  ss << "[";
  for (std::size_t i = 0; i < values.size(); ++i)
  {
    if (i)
      ss << ", ";
    ss << values[i];
  }
  ss << "]";
  return ss.str();
}

std::vector<double> getDoubleList(const ros::NodeHandle& nh, const std::string& key, std::size_t n)
{
  std::vector<double> out;
  XmlRpc::XmlRpcValue value;
  if (!nh.getParam(key, value) || value.getType() != XmlRpc::XmlRpcValue::TypeArray || value.size() != static_cast<int>(n))
    return out;
  for (int i = 0; i < value.size(); ++i)
  {
    if (value[i].getType() == XmlRpc::XmlRpcValue::TypeInt)
      out.push_back(static_cast<int>(value[i]));
    else
      out.push_back(static_cast<double>(value[i]));
  }
  return out;
}

Eigen::Quaterniond normalizedQuat(const std::vector<double>& xyzw)
{
  Eigen::Quaterniond q(xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
  if (q.norm() < kEps)
    return Eigen::Quaterniond::Identity();
  q.normalize();
  return q;
}

Eigen::Isometry3d poseFromTarget(const Eigen::Vector3d& p, const Eigen::Quaterniond& q)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = p;
  T.linear() = q.toRotationMatrix();
  return T;
}

geometry_msgs::Pose poseMsgFromTarget(const Eigen::Vector3d& p, const Eigen::Quaterniond& q_in)
{
  Eigen::Quaterniond q = q_in;
  q.normalize();
  geometry_msgs::Pose msg;
  msg.position.x = p.x();
  msg.position.y = p.y();
  msg.position.z = p.z();
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  msg.orientation.w = q.w();
  return msg;
}

double angleOf(const Eigen::Vector2d& v)
{
  return std::atan2(v.y(), v.x());
}

}  // namespace

ArmAnalyticModel::ArmAnalyticModel(const robot_model::RobotModelConstPtr& model,
                                   const robot_state::RobotStatePtr& state,
                                   const SolverConfig& config,
                                   const ArmInput& input)
  : model_(model), scratch_state_(new robot_state::RobotState(*state)), config_(config), input_(input)
{
  joint_names_ = {input_.prefix + "shoulder_pan_joint", input_.prefix + "shoulder_lift_joint",
                  input_.prefix + "elbow_joint", input_.prefix + "wrist_1_joint",
                  input_.prefix + "wrist_roll_joint"};
}

bool ArmAnalyticModel::initialize(std::string& error)
{
  group_ = model_->getJointModelGroup(input_.group_name);
  if (!group_)
  {
    error = "missing MoveIt group " + input_.group_name;
    return false;
  }
  if (!model_->hasLinkModel(input_.tip_link))
  {
    error = "missing tip link " + input_.tip_link;
    return false;
  }

  scratch_state_->setToDefaultValues();
  scratch_state_->setVariablePosition(joint_names_[0], input_.shoulder_pan);
  scratch_state_->update();

  const Eigen::Isometry3d O1 = jointOrigin(*scratch_state_, joint_names_[1]);
  const Eigen::Isometry3d O2 = jointOrigin(*scratch_state_, joint_names_[2]);
  const Eigen::Isometry3d O3 = jointOrigin(*scratch_state_, joint_names_[3]);
  const Eigen::Isometry3d OP = jointOrigin(*scratch_state_, joint_names_[4]);

  ez_ = jointAxisWorld(*scratch_state_, joint_names_[1]).normalized();
  const Eigen::Vector3d a2 = jointAxisWorld(*scratch_state_, joint_names_[2]).normalized();
  const Eigen::Vector3d a3 = jointAxisWorld(*scratch_state_, joint_names_[3]).normalized();
  if (ez_.dot(a2) < 1.0 - 1e-10 || ez_.dot(a3) < 1.0 - 1e-10)
  {
    error = "PLANAR_ANALYTIC_MODEL_INVALID: q1/q2/q3 axes are not parallel for " + input_.name;
    return false;
  }

  plane_origin_ = O1.translation();
  Eigen::Vector3d v1 = O2.translation() - O1.translation();
  Eigen::Vector3d v2 = O3.translation() - O2.translation();
  Eigen::Vector3d v3 = OP.translation() - O3.translation();
  ex_ = v1 - v1.dot(ez_) * ez_;
  if (ex_.norm() < kEps)
  {
    error = "PLANAR_ANALYTIC_MODEL_INVALID: zero first planar link";
    return false;
  }
  ex_.normalize();
  ey_ = ez_.cross(ex_).normalized();
  T_W_Pi_.linear().col(0) = ex_;
  T_W_Pi_.linear().col(1) = ey_;
  T_W_Pi_.linear().col(2) = ez_;
  T_W_Pi_.translation() = plane_origin_;

  std::vector<Eigen::Vector2d> v;
  v.emplace_back(v1.dot(ex_), v1.dot(ey_));
  v.emplace_back(v2.dot(ex_), v2.dot(ey_));
  v.emplace_back(v3.dot(ex_), v3.dot(ey_));
  lengths_ = {v[0].norm(), v[1].norm(), v[2].norm()};
  const double a1 = angleOf(v[0]);
  const double a2p = angleOf(v[1]);
  const double a3p = angleOf(v[2]);
  bias_ = {normalizeAngle(a1), normalizeAngle(a2p - a1), normalizeAngle(a3p - a2p)};
  z_plane_ = (OP.translation() - plane_origin_).dot(ez_);

  const robot_model::JointModel* roll_joint = model_->getJointModel(joint_names_[4]);
  if (!roll_joint || !roll_joint->getChildLinkModel())
  {
    error = "missing wrist roll joint child link for " + input_.name;
    return false;
  }
  if (roll_joint->getVariableBounds().empty())
  {
    error = "missing wrist roll joint bounds for " + input_.name;
    return false;
  }
  const auto* revolute = dynamic_cast<const robot_model::RevoluteJointModel*>(roll_joint);
  if (!revolute)
  {
    error = "wrist roll joint is not revolute/continuous for " + input_.name;
    return false;
  }
  roll_axis_local_ = revolute->getAxis().normalized();
  T_roll_child_E_ = fixedTransform(roll_joint->getChildLinkModel()->getName(), input_.tip_link);

  if (fixedGammaOrientationMaxError() > 1e-8)
  {
    error = "FIXED_GAMMA_ORIENTATION_DECOUPLING_INVALID: " + input_.name;
    return false;
  }
  double roll_pos = 0.0;
  double roll_rot = 0.0;
  if (!rollModelError(roll_pos, roll_rot) || roll_pos > 1e-8 || roll_rot > 1e-8)
  {
    error = "ROLL_OFFSET_TRANSFORM_MODEL_INVALID: " + input_.name;
    return false;
  }
  if (planarModelMaxError() > 1e-8)
  {
    error = "PLANAR_ANALYTIC_MODEL_INVALID: pivot planar model mismatch for " + input_.name;
    return false;
  }
  return true;
}

Eigen::Isometry3d ArmAnalyticModel::jointOrigin(const robot_state::RobotState& state, const std::string& joint_name) const
{
  const robot_model::JointModel* joint = model_->getJointModel(joint_name);
  return state.getGlobalLinkTransform(joint->getParentLinkModel()) * joint->getChildLinkModel()->getJointOriginTransform();
}

Eigen::Vector3d ArmAnalyticModel::jointAxisWorld(const robot_state::RobotState& state, const std::string& joint_name) const
{
  const robot_model::JointModel* joint = model_->getJointModel(joint_name);
  const auto* revolute = dynamic_cast<const robot_model::RevoluteJointModel*>(joint);
  return jointOrigin(state, joint_name).linear() * revolute->getAxis();
}

Eigen::Isometry3d ArmAnalyticModel::fixedTransform(const std::string& root_link, const std::string& tip_link) const
{
  robot_state::RobotState st(*scratch_state_);
  st.setToDefaultValues();
  st.update();
  return st.getGlobalLinkTransform(root_link).inverse() * st.getGlobalLinkTransform(tip_link);
}

Eigen::Isometry3d ArmAnalyticModel::rollTransform(double q_roll) const
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(q_roll, roll_axis_local_).toRotationMatrix();
  return T * T_roll_child_E_;
}

double ArmAnalyticModel::q3FromGamma(double q1, double q2) const
{
  return (input_.gamma - signs_[0] * q1 - signs_[1] * q2) / signs_[2];
}

Eigen::Isometry3d ArmAnalyticModel::pivotPose(double q1, double q2) const
{
  const double q3 = q3FromGamma(q1, q2);
  robot_state::RobotState st(*scratch_state_);
  st.setVariablePosition(joint_names_[0], input_.shoulder_pan);
  st.setVariablePosition(joint_names_[1], q1);
  st.setVariablePosition(joint_names_[2], q2);
  st.setVariablePosition(joint_names_[3], q3);
  st.setVariablePosition(joint_names_[4], 0.0);
  st.update();
  return jointOrigin(st, joint_names_[4]);
}

Eigen::Vector2d ArmAnalyticModel::planarPivot(double q1, double q2) const
{
  const double q3 = q3FromGamma(q1, q2);
  const double th1 = signs_[0] * q1 + bias_[0];
  const double th2 = signs_[1] * q2 + bias_[1];
  const double th3 = signs_[2] * q3 + bias_[2];
  Eigen::Vector2d p = lengths_[0] * Eigen::Vector2d(std::cos(th1), std::sin(th1));
  p += lengths_[1] * Eigen::Vector2d(std::cos(th1 + th2), std::sin(th1 + th2));
  p += lengths_[2] * Eigen::Vector2d(std::cos(th1 + th2 + th3), std::sin(th1 + th2 + th3));
  return p;
}

double ArmAnalyticModel::planarModelMaxError() const
{
  double max_error = 0.0;
  const std::vector<std::pair<double, double>> tests{{-0.4, 0.1}, {0.0, 0.0}, {0.35, -0.25}, {-0.2, 0.45}, {0.55, -0.4}};
  for (const auto& test : tests)
  {
    const Eigen::Vector2d pp = planarPivot(test.first, test.second);
    const Eigen::Isometry3d T = pivotPose(test.first, test.second);
    const Eigen::Vector3d rel = T.translation() - plane_origin_;
    Eigen::Vector3d pfk(rel.dot(ex_), rel.dot(ey_), rel.dot(ez_));
    Eigen::Vector3d diff(pp.x() - pfk.x(), pp.y() - pfk.y(), z_plane_ - pfk.z());
    max_error = std::max(max_error, diff.norm());
  }
  return max_error;
}

double ArmAnalyticModel::fixedGammaOrientationMaxError() const
{
  double max_error = 0.0;
  bool have_ref = false;
  Eigen::Matrix3d ref = Eigen::Matrix3d::Identity();
  const std::vector<std::pair<double, double>> tests{{-0.4, 0.1}, {0.0, 0.0}, {0.35, -0.25}, {-0.2, 0.45}};
  for (const auto& test : tests)
  {
    const Eigen::Matrix3d R = pivotPose(test.first, test.second).linear();
    if (!have_ref)
    {
      ref = R;
      have_ref = true;
    }
    else
    {
      max_error = std::max(max_error, rotationError(ref, R));
    }
  }
  return max_error;
}

bool ArmAnalyticModel::rollModelError(double& max_pos, double& max_rot) const
{
  max_pos = 0.0;
  max_rot = 0.0;
  const double q1 = 0.25;
  const double q2 = -0.35;
  const double q3 = q3FromGamma(q1, q2);
  robot_state::RobotState st(*scratch_state_);
  st.setVariablePosition(joint_names_[0], input_.shoulder_pan);
  st.setVariablePosition(joint_names_[1], q1);
  st.setVariablePosition(joint_names_[2], q2);
  st.setVariablePosition(joint_names_[3], q3);
  st.update();
  const Eigen::Isometry3d T_W_P = jointOrigin(st, joint_names_[4]);
  for (double qr : {0.0, 0.5, 1.0})
  {
    st.setVariablePosition(joint_names_[4], qr);
    st.update();
    const Eigen::Isometry3d fk = st.getGlobalLinkTransform(input_.tip_link);
    const Eigen::Isometry3d model = T_W_P * rollTransform(qr);
    max_pos = std::max(max_pos, (fk.translation() - model.translation()).norm());
    max_rot = std::max(max_rot, rotationError(fk.linear(), model.linear()));
  }
  return true;
}

Eigen::Isometry3d ArmAnalyticModel::makeTargetPose() const
{
  return poseFromTarget(input_.target_position, input_.target_quaternion);
}

std::vector<Candidate> ArmAnalyticModel::solve(const robot_state::RobotState& current_state) const
{
  std::vector<Candidate> candidates;
  const Eigen::Isometry3d target = makeTargetPose();
  const Eigen::Isometry3d T_W_P = pivotPose(0.2, -0.15);
  const Eigen::Matrix3d R_rel = T_W_P.linear().transpose() * target.linear();
  const Eigen::Matrix3d R_delta = R_rel * T_roll_child_E_.linear().transpose();

  const Eigen::Vector3d vee(R_delta(2, 1) - R_delta(1, 2), R_delta(0, 2) - R_delta(2, 0),
                            R_delta(1, 0) - R_delta(0, 1));
  const double sin_q = 0.5 * roll_axis_local_.dot(vee);
  const double cos_q = clamp((R_delta.trace() - 1.0) * 0.5, -1.0, 1.0);
  const double q_roll_base = std::atan2(sin_q, cos_q);
  const double current_roll = current_state.getVariablePosition(joint_names_[4]);
  const int k = static_cast<int>(std::llround((current_roll - q_roll_base) / (2.0 * M_PI)));
  const double q_roll = q_roll_base + 2.0 * M_PI * k;
  const Eigen::Matrix3d R_check = Eigen::AngleAxisd(q_roll, roll_axis_local_).toRotationMatrix();
  if (rotationError(R_check, R_delta) > config_.orientation_tolerance)
  {
    Candidate c;
    c.reason = "TARGET_ORIENTATION_INCOMPATIBLE_WITH_FIXED_PAN_AND_GAMMA";
    candidates.push_back(c);
    return candidates;
  }

  const Eigen::Vector3d t_P_E = rollTransform(q_roll).translation();
  const Eigen::Vector3d p_W_P = target.translation() - T_W_P.linear() * t_P_E;
  const Eigen::Vector3d rel = p_W_P - plane_origin_;
  const Eigen::Vector3d p_plane(rel.dot(ex_), rel.dot(ey_), rel.dot(ez_));
  if (std::abs(p_plane.z() - z_plane_) > config_.position_tolerance)
  {
    Candidate c;
    c.reason = "TARGET_ROLL_PIVOT_OUT_OF_FIXED_PAN_PLANE";
    candidates.push_back(c);
    return candidates;
  }

  const double theta_P = input_.gamma + bias_[0] + bias_[1] + bias_[2];
  const Eigen::Vector2d p_w = p_plane.head<2>() - lengths_[2] * Eigen::Vector2d(std::cos(theta_P), std::sin(theta_P));
  const double r2 = p_w.squaredNorm();
  double D = (r2 - lengths_[0] * lengths_[0] - lengths_[1] * lengths_[1]) / (2.0 * lengths_[0] * lengths_[1]);
  if (std::abs(D) > 1.0 + 1e-12)
  {
    Candidate c;
    c.reason = "TARGET_OUT_OF_PLANAR_REACH";
    candidates.push_back(c);
    return candidates;
  }
  D = clamp(D, -1.0, 1.0);

  for (const auto& branch_root : std::vector<std::pair<std::string, double>>{{"elbow_up", 1.0}, {"elbow_down", -1.0}})
  {
    const double theta2 = std::atan2(branch_root.second * std::sqrt(std::max(0.0, 1.0 - D * D)), D);
    const double theta1 = std::atan2(p_w.y(), p_w.x()) -
                          std::atan2(lengths_[1] * std::sin(theta2), lengths_[0] + lengths_[1] * std::cos(theta2));
    Candidate c;
    c.branch = branch_root.first;
    const double q1 = (theta1 - bias_[0]) / signs_[0];
    const double q2 = (theta2 - bias_[1]) / signs_[1];
    const double q3 = q3FromGamma(q1, q2);
    c.q = {input_.shoulder_pan, q1, q2, q3, q_roll};
    verifyCandidate(c, target);
    candidates.push_back(c);
  }
  return candidates;
}

bool ArmAnalyticModel::verifyCandidate(Candidate& candidate, const Eigen::Isometry3d& target) const
{
  if (candidate.q.size() != 5)
  {
    candidate.reason = "INTERNAL_INVALID_CANDIDATE";
    return false;
  }
  if (std::abs(candidate.q[0] - input_.shoulder_pan) > 1e-10)
  {
    candidate.reason = "PAN_CONSTRAINT";
    return false;
  }
  const double gamma = signs_[0] * candidate.q[1] + signs_[1] * candidate.q[2] + signs_[2] * candidate.q[3];
  if (std::abs(gamma - input_.gamma) > 1e-10)
  {
    candidate.reason = "GAMMA_CONSTRAINT";
    return false;
  }
  candidate.min_margin = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < joint_names_.size(); ++i)
  {
    double margin = 0.0;
    std::string reason;
    if (!jointWithinMargin(joint_names_[i], candidate.q[i], margin, reason))
    {
      candidate.reason = reason;
      return false;
    }
    candidate.min_margin = std::min(candidate.min_margin, margin);
  }

  robot_state::RobotState st(*scratch_state_);
  for (std::size_t i = 0; i < joint_names_.size(); ++i)
    st.setVariablePosition(joint_names_[i], candidate.q[i]);
  st.update();
  const Eigen::Isometry3d fk = st.getGlobalLinkTransform(input_.tip_link);
  candidate.position_error = (fk.translation() - target.translation()).norm();
  candidate.orientation_error = rotationError(target.linear(), fk.linear());
  if (candidate.position_error > config_.position_tolerance)
  {
    candidate.reason = "POSITION_ERROR";
    return false;
  }
  if (candidate.orientation_error > config_.orientation_tolerance)
  {
    candidate.reason = "ORIENTATION_ERROR";
    return false;
  }
  candidate.valid = true;
  candidate.reason = "VALID";
  return true;
}

bool ArmAnalyticModel::jointWithinMargin(const std::string& joint_name, double value, double& margin, std::string& reason) const
{
  const robot_model::JointModel* jm = model_->getJointModel(joint_name);
  const auto& bounds = jm->getVariableBounds(jm->getName());
  if (!bounds.position_bounded_)
  {
    margin = std::numeric_limits<double>::infinity();
    return true;
  }
  double lo = bounds.min_position_;
  double hi = bounds.max_position_;
  const bool is_planar_task_joint =
      joint_name.find("shoulder_lift_joint") != std::string::npos || joint_name.find("elbow_joint") != std::string::npos ||
      joint_name.find("wrist_1_joint") != std::string::npos;
  if (is_planar_task_joint)
  {
    lo = std::max(lo, -M_PI_2);
    hi = std::min(hi, M_PI_2);
  }

  if (value < lo - 1e-10 || value > hi + 1e-10)
  {
    reason = "JOINT_LIMIT " + joint_name;
    return false;
  }
  margin = std::min(value - lo, hi - value);
  return true;
}

bool ArmAnalyticModel::selfTest(std::string& error) const
{
  const double q1 = input_.name == "left" ? 0.35 : -0.28;
  const double q2 = input_.name == "left" ? -0.22 : 0.31;
  const double q_roll = input_.name == "left" ? 0.4 : -0.55;
  robot_state::RobotState st(*scratch_state_);
  const std::vector<double> q{input_.shoulder_pan, q1, q2, q3FromGamma(q1, q2), q_roll};
  for (std::size_t i = 0; i < joint_names_.size(); ++i)
    st.setVariablePosition(joint_names_[i], q[i]);
  st.update();
  ArmAnalyticModel tmp(*this);
  tmp.input_.target_position = st.getGlobalLinkTransform(input_.tip_link).translation();
  tmp.input_.target_quaternion = Eigen::Quaterniond(st.getGlobalLinkTransform(input_.tip_link).linear());
  const auto candidates = tmp.solve(st);
  bool ok = false;
  for (const auto& c : candidates)
  {
    ROS_INFO_STREAM(input_.name << " self_test " << c.branch << " valid=" << c.valid << " reason=" << c.reason
                                << " ep=" << c.position_error << " eR=" << c.orientation_error);
    ok = ok || (c.valid && c.position_error <= config_.position_tolerance && c.orientation_error <= config_.orientation_tolerance);
  }
  if (!ok)
  {
    error = "SELF_TEST_FAILED " + input_.name;
    return false;
  }
  return true;
}

Eigen::Isometry3d ArmAnalyticModel::currentTipPose(const robot_state::RobotState& state) const
{
  return state.getGlobalLinkTransform(input_.tip_link);
}

double ArmAnalyticModel::currentGamma(const robot_state::RobotState& state) const
{
  return signs_[0] * state.getVariablePosition(joint_names_[1]) + signs_[1] * state.getVariablePosition(joint_names_[2]) +
         signs_[2] * state.getVariablePosition(joint_names_[3]);
}

double ArmAnalyticModel::rotationError(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) const
{
  return std::acos(clamp(((a.transpose() * b).trace() - 1.0) * 0.5, -1.0, 1.0));
}

double ArmAnalyticModel::normalizeAngle(double a) const
{
  while (a > M_PI)
    a -= 2.0 * M_PI;
  while (a < -M_PI)
    a += 2.0 * M_PI;
  return a;
}

void ArmAnalyticModel::printGeometry() const
{
  double roll_pos = 0.0;
  double roll_rot = 0.0;
  rollModelError(roll_pos, roll_rot);
  ROS_INFO_STREAM("[" << input_.name << "] tip=" << input_.tip_link);
  ROS_INFO_STREAM("[" << input_.name << "] q_pan=" << input_.shoulder_pan << " gamma=" << input_.gamma);
  ROS_INFO_STREAM("[" << input_.name << "] plane_origin=" << vec(plane_origin_));
  ROS_INFO_STREAM("[" << input_.name << "] ex=" << vec(ex_) << " ey=" << vec(ey_) << " ez=" << vec(ez_));
  ROS_INFO_STREAM("[" << input_.name << "] z_plane=" << z_plane_);
  ROS_INFO_STREAM("[" << input_.name << "] l1=" << lengths_[0] << " l2=" << lengths_[1] << " l3=" << lengths_[2]);
  ROS_INFO_STREAM("[" << input_.name << "] b1=" << bias_[0] << " b2=" << bias_[1] << " b3=" << bias_[2]);
  ROS_INFO_STREAM("[" << input_.name << "] s1,s2,s3=1,1,1");
  ROS_INFO_STREAM("[" << input_.name << "] roll_axis_local=" << vec(roll_axis_local_));
  ROS_INFO_STREAM("[" << input_.name << "] T_child_to_grasp translation=" << vec(T_roll_child_E_.translation()));
  ROS_INFO_STREAM("[" << input_.name << "] planar_model_max_error=" << planarModelMaxError());
  ROS_INFO_STREAM("[" << input_.name << "] fixed_gamma_orientation_max_error=" << fixedGammaOrientationMaxError());
  ROS_INFO_STREAM("[" << input_.name << "] roll_offset_model_max_pos=" << roll_pos << " max_rot=" << roll_rot);
}

TaskPoseGeometricIKNode::TaskPoseGeometricIKNode(const ros::NodeHandle& nh) : nh_(nh)
{
}

bool TaskPoseGeometricIKNode::loadConfig()
{
  nh_.param("world_frame", config_.world_frame, config_.world_frame);
  nh_.param("joint_margin_rad", config_.joint_margin, config_.joint_margin);
  nh_.param("position_tolerance_m", config_.position_tolerance, config_.position_tolerance);
  nh_.param("orientation_tolerance_rad", config_.orientation_tolerance, config_.orientation_tolerance);
  nh_.param("start_state_tolerance_rad", config_.start_state_tolerance, config_.start_state_tolerance);
  nh_.param("planner_id", config_.planner_id, config_.planner_id);
  nh_.param("planning_time", config_.planning_time, config_.planning_time);
  nh_.param("planning_attempts", config_.planning_attempts, config_.planning_attempts);
  nh_.param("velocity_scaling", config_.velocity_scaling, config_.velocity_scaling);
  nh_.param("acceleration_scaling", config_.acceleration_scaling, config_.acceleration_scaling);
  nh_.param("allow_execute", config_.allow_execute, config_.allow_execute);
  nh_.param("target_arm", config_.target_arm, config_.target_arm);

  auto loadArm = [&](const std::string& ns, ArmInput& arm) {
    arm.name = ns;
    arm.prefix = ns + "_";
    arm.group_name = ns + "_arm";
    nh_.param(ns + "/end_effector_center_link", arm.tip_link, arm.prefix + "grasp_center");
    auto p = getDoubleList(nh_, ns + "/target_position_world", 3);
    auto q = getDoubleList(nh_, ns + "/target_quaternion_xyzw", 4);
    if (p.size() == 3)
      arm.target_position = Eigen::Vector3d(p[0], p[1], p[2]);
    if (q.size() == 4)
      arm.target_quaternion = normalizedQuat(q);
    nh_.param(ns + "/shoulder_pan_rad", arm.shoulder_pan, arm.shoulder_pan);
    nh_.param(ns + "/gamma_rad", arm.gamma, arm.gamma);
  };
  loadArm("left", left_input_);
  loadArm("right", right_input_);
  return true;
}

bool TaskPoseGeometricIKNode::initializeModels(bool build_analytic_models)
{
  robot_model_loader::RobotModelLoader loader("robot_description");
  model_ = loader.getModel();
  if (!model_)
  {
    ROS_ERROR_STREAM("MOVEIT_UNAVAILABLE: robot_description not loaded");
    return false;
  }
  current_state_.reset(new robot_state::RobotState(model_));
  current_state_->setToDefaultValues();
  planning_scene_.reset(new planning_scene::PlanningScene(model_));

  if (!build_analytic_models)
    return true;

  std::string error;
  left_model_.reset(new ArmAnalyticModel(model_, current_state_, config_, left_input_));
  right_model_.reset(new ArmAnalyticModel(model_, current_state_, config_, right_input_));
  if (!left_model_->initialize(error))
  {
    ROS_ERROR_STREAM(error);
    return false;
  }
  if (!right_model_->initialize(error))
  {
    ROS_ERROR_STREAM(error);
    return false;
  }
  left_model_->printGeometry();
  right_model_->printGeometry();
  return true;
}

bool TaskPoseGeometricIKNode::captureCurrent()
{
  moveit::planning_interface::MoveGroupInterface group("dual_arm");
  current_state_ = group.getCurrentState(2.0);
  if (!current_state_)
  {
    ROS_ERROR_STREAM("CURRENT_STATE_UNAVAILABLE");
    return false;
  }
  current_state_->update(true);
  for (const auto* arm : {left_model_.get(), right_model_.get()})
  {
    const Eigen::Isometry3d T = arm->currentTipPose(*current_state_);
    const Eigen::Quaterniond q(T.linear());
    ROS_INFO_STREAM(arm->input().name << ":");
    ROS_INFO_STREAM("  target_position_world: " << vec(T.translation()));
    ROS_INFO_STREAM("  target_quaternion_xyzw: " << quatString(q));
    const auto& names = arm->jointNames();
    ROS_INFO_STREAM("  q_pan: " << current_state_->getVariablePosition(names[0]));
    ROS_INFO_STREAM("  q1_q2_q3_q_roll: "
                    << vec(Eigen::Vector3d(current_state_->getVariablePosition(names[1]),
                                           current_state_->getVariablePosition(names[2]),
                                           current_state_->getVariablePosition(names[3])))
                    << " roll=" << current_state_->getVariablePosition(names[4]));
    ROS_INFO_STREAM("  gamma: " << arm->currentGamma(*current_state_));
  }
  return true;
}

bool TaskPoseGeometricIKNode::selfTest()
{
  std::string error;
  if (!left_model_->selfTest(error) || !right_model_->selfTest(error))
  {
    ROS_ERROR_STREAM(error);
    return false;
  }
  ROS_INFO_STREAM("SELF_TEST_OK");
  return true;
}

bool TaskPoseGeometricIKNode::solve(BimanualSolution& solution)
{
  moveit::planning_interface::MoveGroupInterface group("dual_arm");
  current_state_ = group.getCurrentState(2.0);
  if (!current_state_)
  {
    solution.reason = "CURRENT_STATE_UNAVAILABLE";
    ROS_ERROR_STREAM(solution.reason);
    return false;
  }
  current_state_->update(true);
  planning_scene_->setCurrentState(*current_state_);
  const auto left = left_model_->solve(*current_state_);
  const auto right = right_model_->solve(*current_state_);

  for (const auto& c : left)
    ROS_INFO_STREAM("left " << c.branch << " valid=" << c.valid << " reason=" << c.reason << " ep=" << c.position_error
                            << " eR=" << c.orientation_error << " q=" << doubleList(c.q));
  for (const auto& c : right)
    ROS_INFO_STREAM("right " << c.branch << " valid=" << c.valid << " reason=" << c.reason << " ep=" << c.position_error
                             << " eR=" << c.orientation_error << " q=" << doubleList(c.q));

  double best_cost = std::numeric_limits<double>::infinity();
  double best_margin = -std::numeric_limits<double>::infinity();
  for (const auto& l : left)
  {
    if (!l.valid)
      continue;
    for (const auto& r : right)
    {
      if (!r.valid)
        continue;
      std::map<std::string, double> target;
      for (std::size_t i = 0; i < left_model_->jointNames().size(); ++i)
        target[left_model_->jointNames()[i]] = l.q[i];
      for (std::size_t i = 0; i < right_model_->jointNames().size(); ++i)
        target[right_model_->jointNames()[i]] = r.q[i];
      std::string reason;
      if (!collisionFree(target, reason))
      {
        ROS_WARN_STREAM("reject pair " << l.branch << "/" << r.branch << ": " << reason);
        continue;
      }
      const double cost = candidateCost(target);
      const double margin = std::min(l.min_margin, r.min_margin);
      ROS_INFO_STREAM("accept pair " << l.branch << "/" << r.branch << " collision=free cost=" << cost
                                     << " min_margin=" << margin);
      if (cost < best_cost || (std::abs(cost - best_cost) < 1e-12 && margin > best_margin))
      {
        solution.success = true;
        solution.joint_target = target;
        solution.cost = cost;
        solution.min_margin = margin;
        best_cost = cost;
        best_margin = margin;
      }
    }
  }
  if (!solution.success)
  {
    solution.reason = "NO_VALID_BIMANUAL_ANALYTIC_SOLUTION";
    ROS_ERROR_STREAM(solution.reason);
    return false;
  }
  ROS_INFO_STREAM("q_goal selected cost=" << solution.cost << " min_margin=" << solution.min_margin);
  for (const auto& kv : solution.joint_target)
    ROS_INFO_STREAM("  " << kv.first << ": " << kv.second);
  return true;
}

double TaskPoseGeometricIKNode::candidateCost(const std::map<std::string, double>& target) const
{
  double cost = 0.0;
  for (const auto& kv : target)
  {
    const double d = kv.second - current_state_->getVariablePosition(kv.first);
    cost += d * d;
  }
  return cost;
}

bool TaskPoseGeometricIKNode::collisionFree(const std::map<std::string, double>& target, std::string& reason) const
{
  robot_state::RobotState st(*current_state_);
  for (const auto& kv : target)
    st.setVariablePosition(kv.first, kv.second);
  st.update();
  if (!st.satisfiesBounds())
  {
    reason = "JOINT_LIMIT";
    return false;
  }
  collision_detection::CollisionRequest req;
  collision_detection::CollisionResult res;
  planning_scene_->checkCollision(req, res, st);
  if (res.collision)
  {
    reason = "COLLISION";
    return false;
  }
  return true;
}

bool TaskPoseGeometricIKNode::plan(const BimanualSolution& solution, moveit::planning_interface::MoveGroupInterface::Plan& plan_out)
{
  moveit::planning_interface::MoveGroupInterface group("dual_arm");
  group.setStartStateToCurrentState();
  group.setPlannerId(config_.planner_id);
  group.setPlanningTime(config_.planning_time);
  group.setNumPlanningAttempts(config_.planning_attempts);
  group.setMaxVelocityScalingFactor(config_.velocity_scaling);
  group.setMaxAccelerationScalingFactor(config_.acceleration_scaling);
  group.setJointValueTarget(solution.joint_target);
  auto result = group.plan(plan_out);
  if (result != moveit::planning_interface::MoveItErrorCode::SUCCESS)
  {
    ROS_ERROR_STREAM("DUAL_PATH_PLANNING_FAILED");
    return false;
  }
  ROS_INFO_STREAM("PLAN_SUCCESS trajectory_points=" << plan_out.trajectory_.joint_trajectory.points.size());
  ros::Publisher pub = nh_.advertise<moveit_msgs::DisplayTrajectory>("/move_group/display_planned_path", 1, true);
  moveit_msgs::DisplayTrajectory display;
  display.model_id = model_->getName();
  moveit::core::robotStateToRobotStateMsg(*current_state_, display.trajectory_start);
  display.trajectory.push_back(plan_out.trajectory_);
  ros::Duration(0.2).sleep();
  pub.publish(display);
  return true;
}

bool TaskPoseGeometricIKNode::planPoseTargets(moveit::planning_interface::MoveGroupInterface::Plan& plan_out)
{
  std::string group_name = "dual_arm";
  if (config_.target_arm == "left")
    group_name = "left_arm";
  else if (config_.target_arm == "right")
    group_name = "right_arm";
  else if (config_.target_arm != "dual")
  {
    ROS_ERROR_STREAM("INVALID_TARGET_ARM " << config_.target_arm << " expected left/right/dual");
    return false;
  }

  moveit::planning_interface::MoveGroupInterface group(group_name);
  group.setStartStateToCurrentState();
  group.setPoseReferenceFrame(config_.world_frame);
  group.setPlannerId(config_.planner_id);
  group.setPlanningTime(config_.planning_time);
  group.setNumPlanningAttempts(config_.planning_attempts);
  group.setMaxVelocityScalingFactor(config_.velocity_scaling);
  group.setMaxAccelerationScalingFactor(config_.acceleration_scaling);
  group.clearPoseTargets();

  const geometry_msgs::Pose left_pose = poseMsgFromTarget(left_input_.target_position, left_input_.target_quaternion);
  const geometry_msgs::Pose right_pose = poseMsgFromTarget(right_input_.target_position, right_input_.target_quaternion);
  if (config_.target_arm == "left" || config_.target_arm == "dual")
    group.setPoseTarget(left_pose, left_input_.tip_link);
  if (config_.target_arm == "right" || config_.target_arm == "dual")
    group.setPoseTarget(right_pose, right_input_.tip_link);

  ROS_INFO_STREAM("MOVEIT_POSE_TARGET_MODE: analytic planar validation skipped target_arm=" << config_.target_arm
                                                                                             << " group=" << group_name);
  ROS_INFO_STREAM("left target link=" << left_input_.tip_link << " position=" << vec(left_input_.target_position)
                                      << " quaternion_xyzw=" << quatString(left_input_.target_quaternion));
  ROS_INFO_STREAM("right target link=" << right_input_.tip_link << " position=" << vec(right_input_.target_position)
                                       << " quaternion_xyzw=" << quatString(right_input_.target_quaternion));

  auto result = group.plan(plan_out);
  if (result != moveit::planning_interface::MoveItErrorCode::SUCCESS)
  {
    ROS_ERROR_STREAM("MOVEIT_POSE_TARGET_PLAN_FAILED");
    return false;
  }
  ROS_INFO_STREAM("PLAN_SUCCESS trajectory_points=" << plan_out.trajectory_.joint_trajectory.points.size());

  current_state_ = group.getCurrentState(2.0);
  ros::Publisher pub = nh_.advertise<moveit_msgs::DisplayTrajectory>("/move_group/display_planned_path", 1, true);
  moveit_msgs::DisplayTrajectory display;
  display.model_id = model_->getName();
  if (current_state_)
    moveit::core::robotStateToRobotStateMsg(*current_state_, display.trajectory_start);
  display.trajectory.push_back(plan_out.trajectory_);
  ros::Duration(0.2).sleep();
  pub.publish(display);
  return true;
}

bool TaskPoseGeometricIKNode::execute(const moveit::planning_interface::MoveGroupInterface::Plan& plan_in)
{
  if (!config_.allow_execute)
  {
    ROS_ERROR_STREAM("EXECUTION_DISABLED");
    return false;
  }
  moveit::planning_interface::MoveGroupInterface group("dual_arm");
  auto state = group.getCurrentState(2.0);
  if (!state)
  {
    ROS_ERROR_STREAM("CURRENT_STATE_UNAVAILABLE");
    return false;
  }
  state->update(true);
  if (!plan_in.trajectory_.joint_trajectory.points.empty())
  {
    const auto& names = plan_in.trajectory_.joint_trajectory.joint_names;
    const auto& first = plan_in.trajectory_.joint_trajectory.points.front().positions;
    double max_error = 0.0;
    for (std::size_t i = 0; i < names.size() && i < first.size(); ++i)
      max_error = std::max(max_error, std::abs(state->getVariablePosition(names[i]) - first[i]));
    if (max_error > config_.start_state_tolerance)
    {
      ROS_ERROR_STREAM("EXECUTION_START_STATE_MISMATCH max_error=" << max_error);
      return false;
    }
  }
  auto result = group.execute(plan_in);
  if (result != moveit::planning_interface::MoveItErrorCode::SUCCESS)
  {
    ROS_ERROR_STREAM("EXECUTION_FAILED");
    return false;
  }
  ROS_INFO_STREAM("EXECUTION_COMPLETE");
  return true;
}

bool TaskPoseGeometricIKNode::run(const std::string& mode)
{
  if (!loadConfig())
    return false;

  const bool use_analytic_debug = (mode == "capture_current" || mode == "self_test");
  if (!initializeModels(use_analytic_debug))
    return false;

  if (mode == "capture_current")
    return captureCurrent();
  if (mode == "self_test")
    return selfTest();

  if (mode == "solve")
  {
    ROS_INFO_STREAM("MOVEIT_POSE_TARGET_MODE: analytic planar validation skipped target_arm=" << config_.target_arm);
    ROS_INFO_STREAM("left target link=" << left_input_.tip_link << " position=" << vec(left_input_.target_position)
                                        << " quaternion_xyzw=" << quatString(left_input_.target_quaternion));
    ROS_INFO_STREAM("right target link=" << right_input_.tip_link << " position=" << vec(right_input_.target_position)
                                         << " quaternion_xyzw=" << quatString(right_input_.target_quaternion));
    return true;
  }

  moveit::planning_interface::MoveGroupInterface::Plan plan_result;
  if (!planPoseTargets(plan_result))
    return false;
  if (mode == "plan")
    return true;
  if (mode == "execute")
    return execute(plan_result);

  ROS_ERROR_STREAM("INVALID_MODE " << mode);
  return false;
}

}  // namespace le_dual_arm_screw_control

int main(int argc, char** argv)
{
  ros::init(argc, argv, "task_pose_geometric_ik");
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle nh("~");
  std::string mode = "solve";
  nh.param("mode", mode, mode);
  le_dual_arm_screw_control::TaskPoseGeometricIKNode node(nh);
  return node.run(mode) ? 0 : 1;
}
