#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/PoseStamped.h>
#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <visualization_msgs/MarkerArray.h>

#include <moveit/collision_detection/collision_common.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>

#include <le_dual_arm_screw_control/SolvePreAlign.h>

namespace
{
const std::string kLeftTip = "left_screw_tip_frame";
const std::string kRightTip = "right_nut_entry_frame";

Eigen::Vector3d pointFromPose(const geometry_msgs::Pose& p)
{
  return Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
}

Eigen::Vector3d axisXFromPose(const geometry_msgs::Pose& p)
{
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  if (q.norm() < 1e-9)
    return Eigen::Vector3d::UnitX();
  q.normalize();
  return q.toRotationMatrix().col(0).normalized();
}

double angleDeg(const Eigen::Vector3d& a, const Eigen::Vector3d& b)
{
  const double dot = std::max(-1.0, std::min(1.0, a.normalized().dot(b.normalized())));
  return std::acos(dot) * 180.0 / M_PI;
}

geometry_msgs::PoseStamped makePose(const std::string& frame, const Eigen::Vector3d& p, const Eigen::Vector3d& x_axis)
{
  geometry_msgs::PoseStamped out;
  out.header.frame_id = frame;
  out.header.stamp = ros::Time::now();
  out.pose.position.x = p.x();
  out.pose.position.y = p.y();
  out.pose.position.z = p.z();
  Eigen::Vector3d x = x_axis.normalized();
  Eigen::Vector3d helper = std::fabs(x.dot(Eigen::Vector3d::UnitZ())) > 0.9 ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitZ();
  Eigen::Vector3d y = helper.cross(x).normalized();
  Eigen::Vector3d z = x.cross(y).normalized();
  Eigen::Matrix3d r;
  r.col(0) = x;
  r.col(1) = y;
  r.col(2) = z;
  Eigen::Quaterniond q(r);
  out.pose.orientation.x = q.x();
  out.pose.orientation.y = q.y();
  out.pose.orientation.z = q.z();
  out.pose.orientation.w = q.w();
  return out;
}
}

class DockingGoalSolver
{
public:
  DockingGoalSolver()
    : nh_("~")
    , robot_model_loader_("robot_description")
  {
    ros::service::waitForService("/get_planning_scene", ros::Duration(60.0));
    ros::Duration(2.0).sleep();
    move_group_.reset(new moveit::planning_interface::MoveGroupInterface("dual_arm"));
    joint_names_ = {
      "left_shoulder_pan_joint", "left_shoulder_lift_joint", "left_elbow_joint",
      "left_wrist_1_joint", "left_wrist_roll_joint",
      "right_shoulder_pan_joint", "right_shoulder_lift_joint", "right_elbow_joint",
      "right_wrist_1_joint", "right_wrist_roll_joint"
    };

    nh_.param("weight_position", w_pos_, 1.0);
    nh_.param("weight_axis", w_axis_, 0.25);
    nh_.param("weight_joint", w_joint_, 0.01);
    nh_.param("damping", damping_, 0.04);
    nh_.param("max_iterations", max_iterations_, 80);
    nh_.param("position_tolerance", position_tolerance_, 0.012);
    nh_.param("axis_tolerance_deg", axis_tolerance_deg_, 8.0);
    nh_.param("auto_solve", auto_solve_, false);
    nh_.param("pre_align_distance", default_pre_align_distance_, 0.03);
    nh_.param("max_search_candidates", max_search_candidates_, 125);

    robot_model_ = robot_model_loader_.getModel();
    planning_scene_monitor_.reset(new planning_scene_monitor::PlanningSceneMonitor("robot_description"));
    planning_scene_monitor_->startSceneMonitor();
    planning_scene_monitor_->startStateMonitor();
    planning_scene_monitor_->startWorldGeometryMonitor();

    goal_pub_ = nh_abs_.advertise<sensor_msgs::JointState>("/dual_arm_docking/pre_align_joint_goal", 1, true);
    marker_pub_ = nh_abs_.advertise<visualization_msgs::MarkerArray>("/dual_arm_docking/pre_align_markers", 1, true);
    service_ = nh_abs_.advertiseService("/dual_arm_docking/solve_pre_align", &DockingGoalSolver::solveService, this);

    if (auto_solve_)
      auto_timer_ = nh_.createTimer(ros::Duration(4.0), &DockingGoalSolver::autoSolveTimer, this, true);
  }

private:
  struct Frames
  {
    Eigen::Vector3d p_s, a_s, p_n, a_n;
  };

  bool getCurrentQ(Eigen::VectorXd& q, robot_state::RobotStatePtr& state)
  {
    state = move_group_->getCurrentState(5.0);
    if (!state)
      return false;
    q.resize(joint_names_.size());
    for (std::size_t i = 0; i < joint_names_.size(); ++i)
      q(static_cast<int>(i)) = state->getVariablePosition(joint_names_[i]);
    return true;
  }

  void setQ(robot_state::RobotState& state, const Eigen::VectorXd& q) const
  {
    for (std::size_t i = 0; i < joint_names_.size(); ++i)
      state.setVariablePosition(joint_names_[i], q(static_cast<int>(i)));
    state.update();
  }

  Frames framesForQ(robot_state::RobotState& state, const Eigen::VectorXd& q) const
  {
    setQ(state, q);
    Frames f;
    const Eigen::Isometry3d& ts = state.getGlobalLinkTransform(kLeftTip);
    const Eigen::Isometry3d& tn = state.getGlobalLinkTransform(kRightTip);
    f.p_s = ts.translation();
    f.a_s = ts.rotation().col(0).normalized();
    f.p_n = tn.translation();
    f.a_n = tn.rotation().col(0).normalized();
    return f;
  }

  Eigen::VectorXd residual(robot_state::RobotState& state, const Eigen::VectorXd& q, const Eigen::VectorXd& q0,
                           const Eigen::Vector3d& p_d, const Eigen::Vector3d& a_d, double d_pre)
  {
    Frames f = framesForQ(state, q);
    Eigen::VectorXd r(22);
    r.segment<3>(0) = std::sqrt(w_pos_) * (f.p_n - p_d);
    r.segment<3>(3) = std::sqrt(w_pos_) * (f.p_s - (p_d - d_pre * a_d));
    r.segment<3>(6) = std::sqrt(w_axis_) * f.a_n.cross(a_d);
    r.segment<3>(9) = std::sqrt(w_axis_) * f.a_s.cross(a_d);
    r.segment(12, 10) = std::sqrt(w_joint_) * (q - q0);
    return r;
  }

  bool collisionFree(robot_state::RobotState& state, const Eigen::VectorXd& q, std::string* reason)
  {
    setQ(state, q);
    if (!state.satisfiesBounds())
    {
      if (reason)
        *reason = "joint bounds violated";
      return false;
    }
    planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
    if (!scene)
      return true;
    collision_detection::CollisionRequest req;
    collision_detection::CollisionResult res;
    req.group_name = "dual_arm";
    scene->checkCollision(req, res, state);
    if (res.collision)
    {
      if (reason)
        *reason = "planning scene collision";
      return false;
    }
    return true;
  }

  bool optimize(const Eigen::Vector3d& p_d, const Eigen::Vector3d& a_d, double d_pre,
                const Eigen::VectorXd& q_seed, Eigen::VectorXd& q_out,
                double& nut_err, double& screw_err, double& axis_err, std::string& message)
  {
    robot_state::RobotStatePtr current;
    Eigen::VectorXd q0;
    if (!getCurrentQ(q0, current))
    {
      message = "no current MoveIt state";
      return false;
    }
    robot_state::RobotState state(*current);
    Eigen::VectorXd q = q_seed.size() == 10 ? q_seed : q0;

    for (int iter = 0; iter < max_iterations_; ++iter)
    {
      Eigen::VectorXd r = residual(state, q, q0, p_d, a_d, d_pre);
      Eigen::MatrixXd j(r.size(), q.size());
      const double eps = 1e-4;
      for (int c = 0; c < q.size(); ++c)
      {
        Eigen::VectorXd qp = q;
        qp(c) += eps;
        Eigen::VectorXd rp = residual(state, qp, q0, p_d, a_d, d_pre);
        j.col(c) = (rp - r) / eps;
      }
      Eigen::MatrixXd h = j.transpose() * j + damping_ * damping_ * Eigen::MatrixXd::Identity(q.size(), q.size());
      Eigen::VectorXd step = -h.ldlt().solve(j.transpose() * r);
      const double max_step = 0.08;
      for (int i = 0; i < step.size(); ++i)
        step(i) = std::max(-max_step, std::min(max_step, step(i)));
      q += step;
      setQ(state, q);
      state.enforceBounds();
      for (std::size_t i = 0; i < joint_names_.size(); ++i)
        q(static_cast<int>(i)) = state.getVariablePosition(joint_names_[i]);
      if (step.norm() < 1e-5)
        break;
    }

    Frames f = framesForQ(state, q);
    nut_err = (f.p_n - p_d).norm();
    screw_err = (f.p_s - (p_d - d_pre * a_d)).norm();
    axis_err = std::max(angleDeg(f.a_n, a_d), angleDeg(f.a_s, a_d));
    q_out = q;
    bool ok = nut_err < position_tolerance_ && screw_err < position_tolerance_ && axis_err < axis_tolerance_deg_;
    std::string collision_reason;
    ok = ok && collisionFree(state, q, &collision_reason);
    if (!ok)
    {
      std::ostringstream ss;
      ss << "not feasible: nut_err=" << nut_err << " screw_err=" << screw_err
         << " axis_err_deg=" << axis_err;
      if (!collision_reason.empty())
        ss << " " << collision_reason;
      message = ss.str();
    }
    else
      message = "pre-align solution feasible";
    return ok;
  }

  void publishResult(const Eigen::VectorXd& q, const Eigen::Vector3d& p_d, const Eigen::Vector3d& a_d, double d_pre)
  {
    sensor_msgs::JointState msg;
    msg.header.stamp = ros::Time::now();
    msg.name = joint_names_;
    msg.position.resize(joint_names_.size());
    for (std::size_t i = 0; i < joint_names_.size(); ++i)
      msg.position[i] = q(static_cast<int>(i));
    goal_pub_.publish(msg);

    const std::string path = ros::package::getPath("le_dual_arm_screw_control") + "/config/last_feasible_pre_align.yaml";
    std::ofstream out(path.c_str());
    out << "joint_goal:\n";
    for (std::size_t i = 0; i < joint_names_.size(); ++i)
      out << "  " << joint_names_[i] << ": " << q(static_cast<int>(i)) << "\n";
    out << "p_d: [" << p_d.x() << ", " << p_d.y() << ", " << p_d.z() << "]\n";
    out << "a_d: [" << a_d.x() << ", " << a_d.y() << ", " << a_d.z() << "]\n";
    out << "d_pre: " << d_pre << "\n";
    out.close();

    visualization_msgs::MarkerArray markers;
    addArrow(markers, 0, p_d, a_d, 0.06, 0.0, 0.4, 1.0);
    addArrow(markers, 1, p_d - d_pre * a_d, a_d, d_pre, 1.0, 0.2, 0.1);
    marker_pub_.publish(markers);
  }

  void addArrow(visualization_msgs::MarkerArray& markers, int id, const Eigen::Vector3d& p, const Eigen::Vector3d& axis,
                double length, double r, double g, double b)
  {
    visualization_msgs::Marker m;
    m.header.frame_id = "world";
    m.header.stamp = ros::Time::now();
    m.ns = "pre_align";
    m.id = id;
    m.type = visualization_msgs::Marker::ARROW;
    m.action = visualization_msgs::Marker::ADD;
    geometry_msgs::Point a, c;
    a.x = p.x(); a.y = p.y(); a.z = p.z();
    Eigen::Vector3d tip = p + length * axis.normalized();
    c.x = tip.x(); c.y = tip.y(); c.z = tip.z();
    m.points.push_back(a);
    m.points.push_back(c);
    m.scale.x = 0.006;
    m.scale.y = 0.012;
    m.scale.z = 0.018;
    m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1.0;
    m.lifetime = ros::Duration(0.0);
    markers.markers.push_back(m);
  }

  bool solveService(le_dual_arm_screw_control::SolvePreAlign::Request& req,
                    le_dual_arm_screw_control::SolvePreAlign::Response& res)
  {
    robot_state::RobotStatePtr current;
    Eigen::VectorXd q0;
    if (!getCurrentQ(q0, current))
    {
      res.success = false;
      res.message = "no current joint state";
      return true;
    }

    const double d_pre = req.pre_align_distance > 1e-4 ? req.pre_align_distance : default_pre_align_distance_;
    Frames current_frames = framesForQ(*current, q0);
    Eigen::Vector3d requested_p = pointFromPose(req.nut_entry_target_pose.pose);
    Eigen::Vector3d requested_a = axisXFromPose(req.nut_entry_target_pose.pose);
    if (req.nut_entry_target_pose.header.frame_id.empty())
    {
      requested_p = current_frames.p_n;
      requested_a = current_frames.a_n;
    }

    std::vector<Eigen::Vector3d> candidates;
    candidates.push_back(requested_p);
    if (req.auto_search)
    {
      Eigen::Vector3d center = 0.5 * (current_frames.p_s + current_frames.p_n);
      std::vector<double> half, axis, reso_vec;
      nh_.getParam("search_half_extent", half);
      double resolution = 0.02;
      nh_.param("search_resolution", resolution, 0.02);
      if (half.size() != 3)
        half = {0.15, 0.15, 0.10};
      int count = 0;
      for (double x = -half[0]; x <= half[0] + 1e-9 && count < max_search_candidates_; x += resolution)
        for (double y = -half[1]; y <= half[1] + 1e-9 && count < max_search_candidates_; y += resolution)
          for (double z = -half[2]; z <= half[2] + 1e-9 && count < max_search_candidates_; z += resolution, ++count)
            candidates.push_back(center + Eigen::Vector3d(x, y, z));
    }

    bool best_ok = false;
    double best_cost = std::numeric_limits<double>::infinity();
    Eigen::VectorXd best_q;
    double best_ne = 0, best_se = 0, best_ae = 0;
    std::string last_message;
    for (std::size_t i = 0; i < candidates.size(); ++i)
    {
      Eigen::VectorXd q_sol;
      double ne = 0, se = 0, ae = 0;
      std::string msg;
      bool ok = optimize(candidates[i], requested_a, d_pre, q0, q_sol, ne, se, ae, msg);
      last_message = msg;
      if (ok)
      {
        const double cost = (q_sol - q0).squaredNorm() + 100.0 * (ne + se) + ae;
        if (cost < best_cost)
        {
          best_cost = cost;
          best_ok = true;
          best_q = q_sol;
          requested_p = candidates[i];
          best_ne = ne;
          best_se = se;
          best_ae = ae;
        }
      }
    }

    res.success = best_ok;
    res.message = best_ok ? "auto/manual pre-align solution found" : last_message;
    res.nut_position_error = best_ne;
    res.screw_position_error = best_se;
    res.axis_angle_error_deg = best_ae;
    res.collision_free = best_ok;
    res.solved_nut_entry_pose = makePose("world", requested_p, requested_a);
    res.solved_screw_tip_pose = makePose("world", requested_p - d_pre * requested_a, requested_a);
    res.joint_goal.header.stamp = ros::Time::now();
    res.joint_goal.name = joint_names_;
    res.joint_goal.position.resize(joint_names_.size());
    if (best_ok)
    {
      for (std::size_t i = 0; i < joint_names_.size(); ++i)
        res.joint_goal.position[i] = best_q(static_cast<int>(i));
      publishResult(best_q, requested_p, requested_a, d_pre);
    }
    ROS_INFO_STREAM(res.message);
    return true;
  }

  void autoSolveTimer(const ros::TimerEvent&)
  {
    le_dual_arm_screw_control::SolvePreAlign srv;
    srv.request.auto_search = true;
    srv.request.pre_align_distance = default_pre_align_distance_;
    solveService(srv.request, srv.response);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle nh_abs_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  robot_model_loader::RobotModelLoader robot_model_loader_;
  robot_model::RobotModelPtr robot_model_;
  planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor_;
  ros::Publisher goal_pub_;
  ros::Publisher marker_pub_;
  ros::ServiceServer service_;
  ros::Timer auto_timer_;
  std::vector<std::string> joint_names_;
  double w_pos_, w_axis_, w_joint_, damping_;
  int max_iterations_, max_search_candidates_;
  double position_tolerance_, axis_tolerance_deg_, default_pre_align_distance_;
  bool auto_solve_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "docking_goal_solver");
  ros::AsyncSpinner spinner(2);
  spinner.start();
  DockingGoalSolver solver;
  ros::waitForShutdown();
  return 0;
}
