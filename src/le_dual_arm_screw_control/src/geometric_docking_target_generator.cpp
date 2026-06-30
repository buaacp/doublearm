#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/TransformStamped.h>
#include <ros/ros.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/MarkerArray.h>

#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model/joint_model.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>

#include <le_dual_arm_screw_control/DockingTargetArray.h>
#include <le_dual_arm_screw_control/GenerateGeometricDockingTargets.h>

namespace
{
Eigen::Vector3d paramVector(const ros::NodeHandle& nh, const std::string& name, const Eigen::Vector3d& fallback)
{
  std::vector<double> values;
  if (nh.getParam(name, values) && values.size() == 3)
    return Eigen::Vector3d(values[0], values[1], values[2]);
  return fallback;
}

geometry_msgs::Vector3 toVector3(const Eigen::Vector3d& v)
{
  geometry_msgs::Vector3 out;
  out.x = v.x();
  out.y = v.y();
  out.z = v.z();
  return out;
}

Eigen::Quaterniond orientationWithXAxis(const Eigen::Vector3d& x_axis)
{
  Eigen::Vector3d x = x_axis.normalized();
  Eigen::Vector3d up = std::fabs(x.dot(Eigen::Vector3d::UnitZ())) > 0.95 ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitZ();
  Eigen::Vector3d y = up.cross(x).normalized();
  Eigen::Vector3d z = x.cross(y).normalized();
  Eigen::Matrix3d r;
  r.col(0) = x;
  r.col(1) = y;
  r.col(2) = z;
  return Eigen::Quaterniond(r);
}

geometry_msgs::PoseStamped makePose(const std::string& frame, const Eigen::Vector3d& p, const Eigen::Vector3d& x_axis)
{
  geometry_msgs::PoseStamped pose;
  pose.header.frame_id = frame;
  pose.header.stamp = ros::Time::now();
  pose.pose.position.x = p.x();
  pose.pose.position.y = p.y();
  pose.pose.position.z = p.z();
  Eigen::Quaterniond q = orientationWithXAxis(x_axis);
  pose.pose.orientation.x = q.x();
  pose.pose.orientation.y = q.y();
  pose.pose.orientation.z = q.z();
  pose.pose.orientation.w = q.w();
  return pose;
}

std::string vecStr(const Eigen::Vector3d& v)
{
  std::ostringstream ss;
  ss << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
  return ss.str();
}
}

class GeometricDockingTargetGenerator
{
public:
  GeometricDockingTargetGenerator() : nh_("~"), loader_("robot_description")
  {
    loadParams();
    psm_.reset(new planning_scene_monitor::PlanningSceneMonitor("robot_description"));
    psm_->startStateMonitor("/joint_states");

    candidates_pub_ = root_nh_.advertise<le_dual_arm_screw_control::DockingTargetArray>(
        "/dual_arm_docking/geometric_candidates", 1, true);
    marker_pub_ = root_nh_.advertise<visualization_msgs::MarkerArray>(
        "/dual_arm_docking/geometric_candidate_markers", 1, true);
    service_ = root_nh_.advertiseService(
        "/dual_arm_docking/generate_geometric_targets",
        &GeometricDockingTargetGenerator::serviceCb, this);

    bool auto_generate = false;
    nh_.param("auto_generate", auto_generate, false);
    if (auto_generate)
      timer_ = nh_.createTimer(ros::Duration(3.0), &GeometricDockingTargetGenerator::timerCb, this, true);
  }

private:
  struct GeometryData
  {
    Eigen::Vector3d o_l, o_r;
    Eigen::Vector3d p_s_current, p_n_current;
    Eigen::Vector3d a_s_current, a_n_current, a_insert;
    Eigen::Vector3d c_l, c_r, circle_center, circle_u, plane_v;
    double r_l = 0.0, r_r = 0.0, d = 0.0, h = 0.0;
  };

  void loadParams()
  {
    nh_.param("planning_frame", planning_frame_, std::string("world"));
    nh_.param("target_mode", target_mode_, std::string("fixed_interaction_point"));
    fixed_interaction_point_world_ = paramVector(nh_, "fixed_interaction_point_world", Eigen::Vector3d(0.0505, 0.0, 0.2545));
    fixed_insert_axis_world_ = paramVector(nh_, "fixed_insert_axis_world", Eigen::Vector3d(0.0, 1.0, 0.0));
    nh_.param("pre_docking_gap", pre_docking_gap_, 0.03);
    nh_.param("left_tool_x_sign", left_tool_x_sign_, 1.0);
    nh_.param("right_tool_x_sign", right_tool_x_sign_, 1.0);
    nh_.param("left_task_link", left_task_link_, std::string("left_screw_tip_frame"));
    nh_.param("right_task_link", right_task_link_, std::string("right_nut_entry_frame"));
    nh_.param("left_pan_joint", left_pan_joint_, std::string("left_shoulder_pan_joint"));
    nh_.param("right_pan_joint", right_pan_joint_, std::string("right_shoulder_pan_joint"));
    nh_.param("radius_mode", radius_mode_, std::string("current_state"));
    nh_.param("left_radius_scale", left_radius_scale_, 1.0);
    nh_.param("right_radius_scale", right_radius_scale_, 1.0);
    nh_.param("left_comfort_radius", left_comfort_radius_, 0.0);
    nh_.param("right_comfort_radius", right_comfort_radius_, 0.0);
    nh_.param("axis_source", axis_source_, std::string("current_right_nut_x"));
    nh_.param("screw_x_sign", screw_x_sign_, 1.0);
    nh_.param("nut_x_sign", nut_x_sign_, 1.0);
    nh_.param("pre_align_distance", pre_align_distance_, 0.03);
    nh_.param("candidate_merge_epsilon", candidate_merge_epsilon_, 0.001);
    plane_fallback_up_ = paramVector(nh_, "plane_fallback_up", Eigen::Vector3d::UnitZ());
  }

  bool getCurrentState(robot_state::RobotStatePtr& state, std::string& reason)
  {
    if (!psm_->getStateMonitor())
    {
      reason = "INVALID_AXIS_OR_TF: no current state monitor";
      return false;
    }
    if (!psm_->getStateMonitor()->waitForCurrentState(ros::Time::now(), 5.0))
    {
      reason = "INVALID_AXIS_OR_TF: timed out waiting for /joint_states";
      return false;
    }
    state = psm_->getStateMonitor()->getCurrentState();
    if (!state)
    {
      reason = "INVALID_AXIS_OR_TF: current state is null";
      return false;
    }
    state->update();
    return true;
  }

  bool fillGeometry(const le_dual_arm_screw_control::GenerateGeometricDockingTargets::Request& req,
                    GeometryData& g, std::string& reason)
  {
    robot_state::RobotStatePtr state;
    if (!getCurrentState(state, reason))
      return false;
    const robot_model::JointModel* lj = state->getRobotModel()->getJointModel(left_pan_joint_);
    const robot_model::JointModel* rj = state->getRobotModel()->getJointModel(right_pan_joint_);
    if (!lj || !rj || !lj->getChildLinkModel() || !rj->getChildLinkModel())
    {
      reason = "INVALID_AXIS_OR_TF: shoulder pan joint model not found";
      return false;
    }

    const Eigen::Isometry3d& left_tip = state->getGlobalLinkTransform(left_task_link_);
    const Eigen::Isometry3d& right_tip = state->getGlobalLinkTransform(right_task_link_);
    g.o_l = state->getGlobalLinkTransform(lj->getChildLinkModel()).translation();
    g.o_r = state->getGlobalLinkTransform(rj->getChildLinkModel()).translation();
    g.p_s_current = left_tip.translation();
    g.p_n_current = right_tip.translation();
    g.a_s_current = left_tip.rotation().col(0).normalized();
    g.a_n_current = right_tip.rotation().col(0).normalized();

    if (req.use_current_axis || axis_source_ == "current_right_nut_x")
      g.a_insert = g.a_n_current;
    else
      g.a_insert = Eigen::Vector3d(req.axis_hint_world.x, req.axis_hint_world.y, req.axis_hint_world.z);
    if (g.a_insert.norm() < 1e-6 || !std::isfinite(g.a_insert.norm()))
    {
      reason = "INVALID_AXIS_OR_TF: insertion axis has invalid length";
      return false;
    }
    g.a_insert.normalize();

    const double r_l_current = (g.p_s_current - g.o_l).norm();
    const double r_r_current = (g.p_n_current - g.o_r).norm();
    if (radius_mode_ == "configured")
    {
      g.r_l = left_radius_scale_ * left_comfort_radius_;
      g.r_r = right_radius_scale_ * right_comfort_radius_;
    }
    else
    {
      g.r_l = left_radius_scale_ * r_l_current;
      g.r_r = right_radius_scale_ * r_r_current;
    }
    if (g.r_l <= 1e-6 || g.r_r <= 1e-6)
    {
      reason = "INVALID_RADIUS";
      return false;
    }

    const double d_pre = req.pre_align_distance > 1e-6 ? req.pre_align_distance : pre_align_distance_;
    g.c_l = g.o_l + d_pre * g.a_insert;
    g.c_r = g.o_r;
    Eigen::Vector3d delta = g.c_r - g.c_l;
    g.d = delta.norm();
    if (g.d < 1e-9)
    {
      reason = "NO_SPHERE_INTERSECTION: sphere centers coincide";
      return false;
    }
    g.circle_u = delta / g.d;
    const double min_d = std::fabs(g.r_l - g.r_r);
    const double max_d = g.r_l + g.r_r;
    if (g.d < min_d || g.d > max_d)
    {
      std::ostringstream ss;
      ss << "NO_SPHERE_INTERSECTION: D=" << g.d
         << " r_L_star=" << g.r_l << " r_R_star=" << g.r_r
         << " sum=" << max_d << " abs_diff=" << min_d;
      reason = ss.str();
      return false;
    }
    const double x = (g.r_l * g.r_l - g.r_r * g.r_r + g.d * g.d) / (2.0 * g.d);
    g.circle_center = g.c_l + x * g.circle_u;
    g.h = std::sqrt(std::max(0.0, g.r_l * g.r_l - x * x));

    Eigen::Vector3d a_proj = g.a_insert - g.a_insert.dot(g.circle_u) * g.circle_u;
    if (a_proj.norm() > 1e-6)
      g.plane_v = a_proj.normalized();
    else
    {
      Eigen::Vector3d z_proj = plane_fallback_up_ - plane_fallback_up_.dot(g.circle_u) * g.circle_u;
      if (z_proj.norm() < 1e-6)
        z_proj = Eigen::Vector3d::UnitY() - Eigen::Vector3d::UnitY().dot(g.circle_u) * g.circle_u;
      if (z_proj.norm() < 1e-6)
      {
        reason = "INVALID_AXIS_OR_TF: could not build cooperation plane";
        return false;
      }
      g.plane_v = z_proj.normalized();
    }

    ROS_INFO_STREAM("world -> " << left_task_link_ << " p=" << vecStr(g.p_s_current));
    ROS_INFO_STREAM("world -> " << right_task_link_ << " p=" << vecStr(g.p_n_current));
    ROS_INFO_STREAM("O_L=" << vecStr(g.o_l));
    ROS_INFO_STREAM("O_R=" << vecStr(g.o_r));
    ROS_INFO_STREAM("current screw +X=" << vecStr(g.a_s_current));
    ROS_INFO_STREAM("current nut +X=" << vecStr(g.a_n_current));
    ROS_INFO_STREAM("dot(current screw +X, current nut +X)=" << g.a_s_current.dot(g.a_n_current));
    ROS_INFO_STREAM("a_insert=" << vecStr(g.a_insert));
    ROS_INFO_STREAM("radius_mode=" << radius_mode_ << " r_L_star=" << g.r_l << " r_R_star=" << g.r_r);
    ROS_INFO_STREAM("C_L=" << vecStr(g.c_l) << " C_R=" << vecStr(g.c_r)
                    << " D=" << g.d << " C=" << vecStr(g.circle_center) << " h=" << g.h);
    return true;
  }

  le_dual_arm_screw_control::DockingTargetCandidate makeCandidate(
      uint32_t id, const std::string& branch, const Eigen::Vector3d& p_n,
      const GeometryData& g, double d_pre)
  {
    le_dual_arm_screw_control::DockingTargetCandidate c;
    c.candidate_id = id;
    c.branch = branch;
    Eigen::Vector3d p_s = p_n - d_pre * g.a_insert;
    c.left_screw_target = makePose(planning_frame_, p_s, screw_x_sign_ * g.a_insert);
    c.right_nut_target = makePose(planning_frame_, p_n, nut_x_sign_ * g.a_insert);
    c.insertion_axis_world = toVector3(g.a_insert);
    c.pre_align_distance = d_pre;
    c.left_sphere_residual = std::fabs((p_s - g.o_l).norm() - g.r_l);
    c.right_sphere_residual = std::fabs((p_n - g.o_r).norm() - g.r_r);
    return c;
  }

  le_dual_arm_screw_control::DockingTargetCandidate makeFixedCandidate(
      uint32_t id, const Eigen::Vector3d& p_left, const Eigen::Vector3d& p_right,
      const Eigen::Vector3d& a_insert, double gap)
  {
    le_dual_arm_screw_control::DockingTargetCandidate c;
    c.candidate_id = id;
    c.branch = "fixed_symmetric_pre_dock";
    c.left_screw_target = makePose(planning_frame_, p_left, left_tool_x_sign_ * a_insert);
    c.right_nut_target = makePose(planning_frame_, p_right, right_tool_x_sign_ * a_insert);
    c.insertion_axis_world = toVector3(a_insert);
    c.pre_align_distance = gap;
    c.left_sphere_residual = 0.0;
    c.right_sphere_residual = 0.0;
    return c;
  }

  bool fillCurrentFramesIfAvailable(GeometryData& g)
  {
    robot_state::RobotStatePtr state;
    std::string reason;
    if (!getCurrentState(state, reason))
      return false;
    const Eigen::Isometry3d& left_tip = state->getGlobalLinkTransform(left_task_link_);
    const Eigen::Isometry3d& right_tip = state->getGlobalLinkTransform(right_task_link_);
    g.p_s_current = left_tip.translation();
    g.p_n_current = right_tip.translation();
    g.a_s_current = left_tip.rotation().col(0).normalized();
    g.a_n_current = right_tip.rotation().col(0).normalized();
    return true;
  }

  bool generateFixed(le_dual_arm_screw_control::DockingTargetArray& arr, std::string& reason, GeometryData& g)
  {
    static const Eigen::Vector3d kLeftShoulder(0.0505, -0.25, 0.1045);
    static const Eigen::Vector3d kRightShoulder(0.0505, 0.25, 0.1045);
    g.o_l = kLeftShoulder;
    g.o_r = kRightShoulder;
    g.c_l = fixed_interaction_point_world_;
    g.c_r = fixed_interaction_point_world_;
    g.circle_center = fixed_interaction_point_world_;
    g.a_insert = fixed_insert_axis_world_;

    const double axis_norm = g.a_insert.norm();
    if (!std::isfinite(axis_norm) || axis_norm <= 1e-9)
    {
      reason = "FIXED_TARGET_GEOMETRY_INVALID: ||a_insert|| <= 1e-9";
      return false;
    }
    g.a_insert.normalize();

    const double gap = pre_docking_gap_;
    if (!std::isfinite(gap) || gap <= 1e-9)
    {
      reason = "FIXED_TARGET_GEOMETRY_INVALID: pre_docking_gap <= 0";
      return false;
    }

    const Eigen::Vector3d c = fixed_interaction_point_world_;
    const Eigen::Vector3d p_left = c - 0.5 * gap * g.a_insert;
    const Eigen::Vector3d p_right = c + 0.5 * gap * g.a_insert;
    const Eigen::Vector3d delta = p_right - p_left;
    const double distance = delta.norm();
    const double collinear_error = delta.cross(g.a_insert).norm();
    if (collinear_error > 1e-6)
    {
      reason = "FIXED_TARGET_GEOMETRY_INVALID: target segment not collinear with a_insert";
      return false;
    }
    if (std::fabs(distance - gap) > 1e-6)
    {
      reason = "FIXED_TARGET_GEOMETRY_INVALID: target gap mismatch";
      return false;
    }
    if (std::fabs(p_left.x() - 0.0505) > 1e-6 || std::fabs(p_right.x() - 0.0505) > 1e-6)
    {
      reason = "FIXED_TARGET_GEOMETRY_INVALID: targets not on common plane x=0.0505";
      return false;
    }

    const double height_above_shoulders = c.z() - 0.1045;
    const double rho_l = std::sqrt(std::pow(p_left.y() - kLeftShoulder.y(), 2) + std::pow(p_left.z() - kLeftShoulder.z(), 2));
    const double rho_r = std::sqrt(std::pow(p_right.y() - kRightShoulder.y(), 2) + std::pow(p_right.z() - kRightShoulder.z(), 2));
    const double plane_angle_deg = std::asin(std::min(1.0, std::fabs(g.a_insert.x()))) * 180.0 / M_PI;

    g.r_l = (p_left - kLeftShoulder).norm();
    g.r_r = (p_right - kRightShoulder).norm();
    g.h = 0.0;
    g.circle_u = Eigen::Vector3d::UnitY();
    g.plane_v = Eigen::Vector3d::UnitZ();
    fillCurrentFramesIfAvailable(g);

    arr.header.frame_id = planning_frame_;
    arr.header.stamp = ros::Time::now();
    arr.candidates.push_back(makeFixedCandidate(0, p_left, p_right, g.a_insert, gap));

    std::ostringstream ss;
    ss << std::fixed << std::setprecision(9);
    ss << "fixed_symmetric_pre_dock geometry:\n"
       << "  interaction point C=" << vecStr(c) << "\n"
       << "  insert axis a_insert=" << vecStr(g.a_insert) << "\n"
       << "  pre-docking gap g_pre=" << gap << "\n"
       << "  left target position P_left=" << vecStr(p_left) << "\n"
       << "  right target position P_right=" << vecStr(p_right) << "\n"
       << "  left target local +X direction=" << vecStr(left_tool_x_sign_ * g.a_insert) << "\n"
       << "  right target local +X direction=" << vecStr(right_tool_x_sign_ * g.a_insert) << "\n"
       << "  height C.z - shoulder_z=" << height_above_shoulders << "\n"
       << "  rho_L=" << rho_l << " rho_R=" << rho_r << "\n"
       << "  common-plane deviation angle=" << plane_angle_deg << " deg";
    ROS_INFO_STREAM(ss.str());
    return true;
  }

  void publishTf(const le_dual_arm_screw_control::DockingTargetCandidate& c)
  {
    publishOneTf("geometric_candidate_" + c.branch + "_nut", c.right_nut_target);
    publishOneTf("geometric_candidate_" + c.branch + "_screw", c.left_screw_target);
  }

  void publishOneTf(const std::string& child, const geometry_msgs::PoseStamped& p)
  {
    geometry_msgs::TransformStamped t;
    t.header = p.header;
    t.child_frame_id = child;
    t.transform.translation.x = p.pose.position.x;
    t.transform.translation.y = p.pose.position.y;
    t.transform.translation.z = p.pose.position.z;
    t.transform.rotation = p.pose.orientation;
    tf_broadcaster_.sendTransform(t);
  }

  void publishMarkers(const GeometryData& g, const le_dual_arm_screw_control::DockingTargetArray& arr)
  {
    visualization_msgs::MarkerArray ma;
    addPoint(ma, 1, "shoulders", g.o_l, 1.0, 0.0, 0.0, "O_L");
    addPoint(ma, 2, "shoulders", g.o_r, 0.0, 0.4, 1.0, "O_R");
    addPoint(ma, 3, "centers", g.c_l, 1.0, 0.4, 0.0, "C_L");
    addPoint(ma, 4, "centers", g.c_r, 0.0, 0.8, 1.0, "C_R");
    addArrow(ma, 10, "current_axes", g.p_s_current, g.a_s_current, 0.06, 1.0, 0.0, 0.0);
    addArrow(ma, 11, "current_axes", g.p_n_current, g.a_n_current, 0.06, 0.0, 0.6, 1.0);
    addArrow(ma, 12, "insert_axis", g.circle_center, g.a_insert, 0.08, 0.0, 1.0, 0.0);
    addCircle(ma, 20, "intersection_circle", g.circle_center, g.circle_u, g.h, 0.8, 0.8, 0.1);
    for (std::size_t i = 0; i < arr.candidates.size(); ++i)
    {
      Eigen::Vector3d pn(arr.candidates[i].right_nut_target.pose.position.x,
                         arr.candidates[i].right_nut_target.pose.position.y,
                         arr.candidates[i].right_nut_target.pose.position.z);
      Eigen::Vector3d ps(arr.candidates[i].left_screw_target.pose.position.x,
                         arr.candidates[i].left_screw_target.pose.position.y,
                         arr.candidates[i].left_screw_target.pose.position.z);
      addPoint(ma, 100 + i * 10, "candidates", pn, 0.0, 1.0, 1.0, arr.candidates[i].branch + "_N");
      addPoint(ma, 101 + i * 10, "candidates", ps, 1.0, 0.5, 0.0, arr.candidates[i].branch + "_S");
      addLine(ma, 102 + i * 10, "pre_align_segment", ps, pn, 1.0, 1.0, 1.0);
      addArrow(ma, 103 + i * 10, "candidate_axis", ps, g.a_insert, 0.05, 1.0, 0.2, 0.2);
    }
    marker_pub_.publish(ma);
  }

  void addPoint(visualization_msgs::MarkerArray& ma, int id, const std::string& ns, const Eigen::Vector3d& p,
                double r, double g, double b, const std::string& label)
  {
    visualization_msgs::Marker s;
    s.header.frame_id = planning_frame_;
    s.header.stamp = ros::Time::now();
    s.ns = ns;
    s.id = id;
    s.type = visualization_msgs::Marker::SPHERE;
    s.action = visualization_msgs::Marker::ADD;
    s.pose.position.x = p.x();
    s.pose.position.y = p.y();
    s.pose.position.z = p.z();
    s.pose.orientation.w = 1.0;
    s.scale.x = s.scale.y = s.scale.z = 0.012;
    s.color.r = r; s.color.g = g; s.color.b = b; s.color.a = 1.0;
    ma.markers.push_back(s);
    visualization_msgs::Marker t = s;
    t.id = id + 1000;
    t.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    t.text = label;
    t.pose.position.z += 0.025;
    t.scale.z = 0.025;
    ma.markers.push_back(t);
  }

  void addArrow(visualization_msgs::MarkerArray& ma, int id, const std::string& ns, const Eigen::Vector3d& p,
                const Eigen::Vector3d& axis, double length, double r, double g, double b)
  {
    visualization_msgs::Marker m;
    m.header.frame_id = planning_frame_;
    m.header.stamp = ros::Time::now();
    m.ns = ns;
    m.id = id;
    m.type = visualization_msgs::Marker::ARROW;
    m.action = visualization_msgs::Marker::ADD;
    geometry_msgs::Point a, c;
    a.x = p.x(); a.y = p.y(); a.z = p.z();
    Eigen::Vector3d q = p + length * axis.normalized();
    c.x = q.x(); c.y = q.y(); c.z = q.z();
    m.points.push_back(a); m.points.push_back(c);
    m.scale.x = 0.004; m.scale.y = 0.009; m.scale.z = 0.012;
    m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1.0;
    ma.markers.push_back(m);
  }

  void addLine(visualization_msgs::MarkerArray& ma, int id, const std::string& ns,
               const Eigen::Vector3d& a, const Eigen::Vector3d& b, double r, double g, double bl)
  {
    visualization_msgs::Marker m;
    m.header.frame_id = planning_frame_;
    m.header.stamp = ros::Time::now();
    m.ns = ns;
    m.id = id;
    m.type = visualization_msgs::Marker::LINE_STRIP;
    m.action = visualization_msgs::Marker::ADD;
    m.scale.x = 0.003;
    m.color.r = r; m.color.g = g; m.color.b = bl; m.color.a = 1.0;
    geometry_msgs::Point p;
    p.x = a.x(); p.y = a.y(); p.z = a.z(); m.points.push_back(p);
    p.x = b.x(); p.y = b.y(); p.z = b.z(); m.points.push_back(p);
    ma.markers.push_back(m);
  }

  void addCircle(visualization_msgs::MarkerArray& ma, int id, const std::string& ns, const Eigen::Vector3d& c,
                 const Eigen::Vector3d& normal, double radius, double r, double g, double b)
  {
    visualization_msgs::Marker m;
    m.header.frame_id = planning_frame_;
    m.header.stamp = ros::Time::now();
    m.ns = ns;
    m.id = id;
    m.type = visualization_msgs::Marker::LINE_STRIP;
    m.action = visualization_msgs::Marker::ADD;
    m.scale.x = 0.002;
    m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1.0;
    Eigen::Vector3d e1 = normal.unitOrthogonal().normalized();
    Eigen::Vector3d e2 = normal.cross(e1).normalized();
    for (int i = 0; i <= 72; ++i)
    {
      double th = 2.0 * M_PI * static_cast<double>(i) / 72.0;
      Eigen::Vector3d p = c + radius * (std::cos(th) * e1 + std::sin(th) * e2);
      geometry_msgs::Point gp;
      gp.x = p.x(); gp.y = p.y(); gp.z = p.z();
      m.points.push_back(gp);
    }
    ma.markers.push_back(m);
  }

  bool serviceCb(le_dual_arm_screw_control::GenerateGeometricDockingTargets::Request& req,
                 le_dual_arm_screw_control::GenerateGeometricDockingTargets::Response& res)
  {
    GeometryData g;
    std::string reason;
    le_dual_arm_screw_control::DockingTargetArray arr;
    if (target_mode_ == "fixed_interaction_point")
    {
      if (!generateFixed(arr, reason, g))
      {
        res.success = false;
        res.reason = reason;
        ROS_WARN_STREAM(reason);
        return true;
      }
    }
    else if (!fillGeometry(req, g, reason))
    {
      res.success = false;
      res.reason = reason;
      ROS_WARN_STREAM(reason);
      return true;
    }
    if (target_mode_ != "fixed_interaction_point")
    {
      const double d_pre = req.pre_align_distance > 1e-6 ? req.pre_align_distance : pre_align_distance_;
      arr.header.frame_id = planning_frame_;
      arr.header.stamp = ros::Time::now();
      if (g.h < candidate_merge_epsilon_)
      {
        arr.candidates.push_back(makeCandidate(0, "TANGENT", g.circle_center, g, d_pre));
      }
      else
      {
        arr.candidates.push_back(makeCandidate(0, "PLUS", g.circle_center + g.h * g.plane_v, g, d_pre));
        arr.candidates.push_back(makeCandidate(1, "MINUS", g.circle_center - g.h * g.plane_v, g, d_pre));
      }
    }
    for (std::size_t i = 0; i < arr.candidates.size(); ++i)
      publishTf(arr.candidates[i]);
    candidates_pub_.publish(arr);
    publishMarkers(g, arr);

    res.success = true;
    res.reason = target_mode_ == "fixed_interaction_point" ? "FIXED_GEOMETRIC_TARGET_OK" : "GEOMETRIC_TARGETS_OK";
    res.candidates = arr.candidates;
    last_data_ = g;
    ROS_INFO_STREAM("generated " << arr.candidates.size() << " geometric docking candidate(s)");
    return true;
  }

  void timerCb(const ros::TimerEvent&)
  {
    le_dual_arm_screw_control::GenerateGeometricDockingTargets srv;
    srv.request.use_current_axis = true;
    srv.request.pre_align_distance = pre_align_distance_;
    serviceCb(srv.request, srv.response);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle root_nh_;
  robot_model_loader::RobotModelLoader loader_;
  planning_scene_monitor::PlanningSceneMonitorPtr psm_;
  ros::Publisher candidates_pub_;
  ros::Publisher marker_pub_;
  ros::ServiceServer service_;
  ros::Timer timer_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  GeometryData last_data_;

  std::string planning_frame_, target_mode_, left_task_link_, right_task_link_, left_pan_joint_, right_pan_joint_;
  std::string radius_mode_, axis_source_;
  Eigen::Vector3d fixed_interaction_point_world_, fixed_insert_axis_world_;
  double pre_docking_gap_, left_tool_x_sign_, right_tool_x_sign_;
  double left_radius_scale_, right_radius_scale_, left_comfort_radius_, right_comfort_radius_;
  double screw_x_sign_, nut_x_sign_, pre_align_distance_, candidate_merge_epsilon_;
  Eigen::Vector3d plane_fallback_up_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "geometric_docking_target_generator");
  ros::AsyncSpinner spinner(2);
  spinner.start();
  GeometricDockingTargetGenerator node;
  ros::waitForShutdown();
  return 0;
}
