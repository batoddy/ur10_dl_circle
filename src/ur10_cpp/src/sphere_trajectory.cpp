// Moves the tip of the L attachment (frame l_tip) once around a circle on a sphere ("the rim")
// using MoveIt: plan to the start pose, plan one lap, then execute it. Two planners
//   cartesian  computeCartesianPath through waypoints on the circle (straight segments),
//              time-parameterised here with TOTG
//   pilz_circ  the lap split into circular arcs, each planned as a Pilz CIRC request (interim
//              point on the arc). Pilz moves each arc from rest to rest, so the arcs are joined
//              with a stop at every junction
//
// Geometry: the circle lies in a plane through the sphere centre, tilted by tilt_deg about the
// world X axis (0 means horizontal, i.e. the equator). Tool frame at angle theta:
//   y = radial outward, z = opposite of the plane normal (down for tilt 0), x = tangent.
// In "fixed" orientation mode the orientation at the start angle is kept for the whole lap.

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/position_constraint.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace
{
using MoveGroup = moveit::planning_interface::MoveGroupInterface;

template <typename T>
T param(const rclcpp::Node::SharedPtr& node, const std::string& name, const T& default_value)
{
  if (!node->has_parameter(name))
    node->declare_parameter<T>(name, default_value);
  return node->get_parameter(name).get_value<T>();
}

struct Circle
{
  Eigen::Vector3d center;
  Eigen::Vector3d u;  // unit vectors spanning the circle plane
  Eigen::Vector3d v;
  Eigen::Vector3d n;  // u x v
  double radius;

  Circle(const Eigen::Vector3d& c, double r, double tilt_rad) : center(c), radius(r)
  {
    u = Eigen::Vector3d::UnitX();
    v = Eigen::Vector3d(0.0, std::cos(tilt_rad), std::sin(tilt_rad));
    n = u.cross(v);
  }

  Eigen::Vector3d radial(double theta) const { return std::cos(theta) * u + std::sin(theta) * v; }

  geometry_msgs::msg::Pose tipPose(double theta, double orientation_theta) const
  {
    const Eigen::Vector3d p = center + radius * radial(theta);
    const Eigen::Vector3d y = radial(orientation_theta);
    const Eigen::Vector3d z = -n;
    const Eigen::Vector3d x = y.cross(z);
    Eigen::Matrix3d rot;
    rot.col(0) = x;
    rot.col(1) = y;
    rot.col(2) = z;
    const Eigen::Quaterniond q(rot);

    geometry_msgs::msg::Pose pose;
    pose.position.x = p.x();
    pose.position.y = p.y();
    pose.position.z = p.z();
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    return pose;
  }
};

// Poses for one lap starting at start_theta, k = 0..count (the last one closes the circle).
std::vector<geometry_msgs::msg::Pose> lapPoses(const Circle& circle, double start_theta, double direction,
                                               int count, bool fixed_orientation)
{
  std::vector<geometry_msgs::msg::Pose> poses;
  for (int k = 0; k <= count; ++k)
  {
    const double theta = start_theta + direction * 2.0 * M_PI * k / count;
    poses.push_back(circle.tipPose(theta, fixed_orientation ? start_theta : theta));
  }
  return poses;
}

visualization_msgs::msg::MarkerArray makeMarkers(const Circle& circle, const std::string& frame,
                                                 const std::vector<geometry_msgs::msg::Pose>& lap)
{
  visualization_msgs::msg::MarkerArray array;

  visualization_msgs::msg::Marker sphere;
  sphere.header.frame_id = frame;
  sphere.ns = "sphere";
  sphere.id = 0;
  sphere.type = visualization_msgs::msg::Marker::SPHERE;
  sphere.action = visualization_msgs::msg::Marker::ADD;
  sphere.pose.position.x = circle.center.x();
  sphere.pose.position.y = circle.center.y();
  sphere.pose.position.z = circle.center.z();
  sphere.pose.orientation.w = 1.0;
  sphere.scale.x = sphere.scale.y = sphere.scale.z = 2.0 * circle.radius;
  sphere.color.r = 0.2f;
  sphere.color.g = 0.6f;
  sphere.color.b = 1.0f;
  sphere.color.a = 0.15f;
  array.markers.push_back(sphere);

  visualization_msgs::msg::Marker rim;
  rim.header.frame_id = frame;
  rim.ns = "rim";
  rim.id = 1;
  rim.type = visualization_msgs::msg::Marker::LINE_STRIP;
  rim.action = visualization_msgs::msg::Marker::ADD;
  rim.pose.orientation.w = 1.0;
  rim.scale.x = 0.01;
  rim.color.r = 0.1f;
  rim.color.g = 1.0f;
  rim.color.b = 0.3f;
  rim.color.a = 1.0f;
  for (const auto& pose : lap)
    rim.points.push_back(pose.position);
  array.markers.push_back(rim);
  return array;
}

enum class Approach
{
  Ok,
  NoIk,
  TooFar,
  PlanFailed
};

}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("sphere_trajectory", options);
  const auto logger = node->get_logger();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });
  const auto finish = [&](int code) {
    rclcpp::shutdown();
    spinner.join();
    return code;
  };

  const auto group = param<std::string>(node, "group", "ur_manipulator");
  const auto tip_link = param<std::string>(node, "tip_link", "l_tip");
  const Eigen::Vector3d center(param<double>(node, "center_x", 0.6), param<double>(node, "center_y", 0.0),
                               param<double>(node, "center_z", 0.5));
  const double radius = param<double>(node, "radius", 0.25);
  const double tilt_deg = param<double>(node, "tilt_deg", 0.0);
  const double start_angle_deg = param<double>(node, "start_angle_deg", 0.0);
  const int num_waypoints = param<int>(node, "num_waypoints", 72);
  const double eef_step = param<double>(node, "eef_step", 0.01);
  const double velocity_scaling = param<double>(node, "velocity_scaling", 0.2);
  const double acceleration_scaling = param<double>(node, "acceleration_scaling", 0.2);
  const auto orientation = param<std::string>(node, "orientation", "tangent");
  const bool execute = param<bool>(node, "execute", true);
  const auto planner = param<std::string>(node, "planner", "cartesian");
  const int pilz_arcs = param<int>(node, "pilz_arcs", 4);
  // Posture with the tool pointing down, used as the starting point (and IK seed) for the approach.
  const auto ready_joints =
      param<std::vector<double>>(node, "ready_joints", { 0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0 });
  // Largest joint change (rad) for which the start of the rim is approached directly from the
  // current posture. Beyond that the ready posture is used first. 0 always uses the ready posture.
  const double max_direct_joint_change = param<double>(node, "max_direct_joint_change", 1.5);

  if (radius <= 0.0 || num_waypoints < 8 || (orientation != "tangent" && orientation != "fixed") ||
      (planner != "cartesian" && planner != "pilz_circ") || pilz_arcs < 2 || max_direct_joint_change < 0.0)
  {
    RCLCPP_ERROR(logger, "Invalid parameters: need radius > 0, num_waypoints >= 8, orientation tangent|fixed, "
                         "planner cartesian|pilz_circ, pilz_arcs >= 2 and max_direct_joint_change >= 0");
    return finish(1);
  }
  const Circle circle(center, radius, tilt_deg * M_PI / 180.0);
  const double start_theta = start_angle_deg * M_PI / 180.0;
  const bool fixed_orientation = orientation == "fixed";

  MoveGroup move_group(node, group);
  move_group.setEndEffectorLink(tip_link);
  move_group.setPoseReferenceFrame(move_group.getPlanningFrame());
  move_group.setMaxVelocityScalingFactor(velocity_scaling);
  move_group.setMaxAccelerationScalingFactor(acceleration_scaling);
  move_group.setPlanningTime(10.0);
  move_group.setNumPlanningAttempts(5);
  const std::string frame = move_group.getPlanningFrame();

  // RViz (a Marker display on /sphere_trajectory/markers) shows the sphere and the rim path.
  auto marker_pub = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      "sphere_trajectory/markers", rclcpp::QoS(1).transient_local());
  const auto markers = makeMarkers(circle, frame, lapPoses(circle, start_theta, 1.0, num_waypoints, false));
  marker_pub->publish(markers);
  auto marker_timer = node->create_wall_timer(std::chrono::seconds(1), [&]() { marker_pub->publish(markers); });

  RCLCPP_INFO(logger,
              "Sphere centre (%.2f, %.2f, %.2f) m, radius %.2f m, tilt %.0f deg, orientation '%s', tip link '%s', "
              "planner '%s'",
              circle.center.x(), circle.center.y(), circle.center.z(), radius, tilt_deg, orientation.c_str(),
              tip_link.c_str(), planner.c_str());

  // 1. Go to the start of the rim. The IK solver returns arbitrary joint-angle branches (for
  //    example shoulder_lift + 2*pi) when seeded from a far away posture, and a plan to such a
  //    solution winds through the ground. So solve IK for the start pose seeded from the current
  //    posture first, and go there directly if that is a nearby posture. Otherwise (or if that
  //    plan fails) go to a "ready" posture first and solve IK from there.
  const auto start_pose = circle.tipPose(start_theta, start_theta);

  // Plans a joint-space move to the IK solution for the start pose, seeded from the current
  // posture. Returns TooFar without planning if a joint would change by more than max_change.
  const auto planToStart = [&](double max_change, MoveGroup::Plan& plan, double& largest_change) {
    move_group.setStartStateToCurrentState();
    if (!move_group.setJointValueTarget(start_pose, tip_link))
      return Approach::NoIk;
    std::vector<double> target;
    move_group.getJointValueTarget(target);
    const std::vector<double> current = move_group.getCurrentJointValues();
    largest_change = 0.0;
    for (std::size_t i = 0; i < target.size() && i < current.size(); ++i)
      largest_change = std::max(largest_change, std::abs(target[i] - current[i]));
    if (largest_change > max_change)
      return Approach::TooFar;
    return move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS ? Approach::Ok : Approach::PlanFailed;
  };

  MoveGroup::Plan to_start;
  bool direct = false;
  if (max_direct_joint_change > 0.0)
  {
    double change = 0.0;
    switch (planToStart(max_direct_joint_change, to_start, change))
    {
      case Approach::Ok:
        direct = true;
        RCLCPP_INFO(logger, "Direct approach to the start of the rim (largest joint change %.2f rad), "
                            "skipping the ready posture.", change);
        break;
      case Approach::TooFar:
        RCLCPP_INFO(logger, "The IK solution for the start of the rim from the current posture changes a joint by "
                            "%.2f rad (limit %.2f), going via the ready posture.", change, max_direct_joint_change);
        break;
      case Approach::NoIk:
        RCLCPP_INFO(logger, "No IK solution for the start of the rim from the current posture, going via the "
                            "ready posture.");
        break;
      case Approach::PlanFailed:
        RCLCPP_INFO(logger, "Could not plan a direct approach, going via the ready posture.");
        break;
    }
  }
  else
  {
    RCLCPP_INFO(logger, "max_direct_joint_change is 0, going via the ready posture.");
  }

  if (!direct)
  {
    move_group.setStartStateToCurrentState();
    move_group.setJointValueTarget(ready_joints);
    MoveGroup::Plan to_ready;
    if (move_group.plan(to_ready) != moveit::core::MoveItErrorCode::SUCCESS)
    {
      RCLCPP_ERROR(logger, "Could not plan to the ready posture.");
      return finish(2);
    }
    if (!execute)
    {
      RCLCPP_WARN(logger, "execute:=false, stopping after planning the move to the ready posture.");
      return finish(0);
    }
    if (move_group.execute(to_ready) != moveit::core::MoveItErrorCode::SUCCESS)
    {
      RCLCPP_ERROR(logger, "Moving to the ready posture failed.");
      return finish(3);
    }
    double change = 0.0;
    const auto result = planToStart(std::numeric_limits<double>::infinity(), to_start, change);
    if (result != Approach::Ok)
    {
      RCLCPP_ERROR(logger, result == Approach::NoIk ? "No IK solution for the start of the rim. Try another center, "
                                                      "radius or tilt."
                                                    : "Could not plan to the start of the rim.");
      return finish(2);
    }
  }
  if (!execute)
  {
    RCLCPP_WARN(logger, "execute:=false, stopping after planning the approach.");
    return finish(0);
  }
  if (move_group.execute(to_start) != moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_ERROR(logger, "Could not move to the start of the rim.");
    return finish(3);
  }
  RCLCPP_INFO(logger, "At the start of the rim.");

  // 2. Plan one lap. A full lap turns wrist 3 by 2*pi and its limit is +-2*pi, so try both
  //    directions and use the one the arm can complete.
  const auto robot_state = move_group.getCurrentState(10.0);
  if (!robot_state)
  {
    RCLCPP_ERROR(logger, "Could not read the current robot state.");
    return finish(5);
  }

  // Number of waypoints of a trajectory that MoveIt reports as invalid (collision, joint limits).
  // Pilz output is not validated by move_group here (see ur10_moveit.launch.py), so do it here.
  auto validity_client = node->create_client<moveit_msgs::srv::GetStateValidity>("check_state_validity");
  const auto countInvalid = [&](const moveit_msgs::msg::RobotTrajectory& trajectory_msg) -> int {
    if (!validity_client->wait_for_service(std::chrono::seconds(10)))
      return -1;
    int invalid = 0;
    for (const auto& point : trajectory_msg.joint_trajectory.points)
    {
      auto request = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
      request->group_name = group;
      request->robot_state.joint_state.name = trajectory_msg.joint_trajectory.joint_names;
      request->robot_state.joint_state.position = point.positions;
      auto future = validity_client->async_send_request(request);
      if (future.wait_for(std::chrono::seconds(10)) != std::future_status::ready)
        return -1;
      invalid += future.get()->valid ? 0 : 1;
    }
    return invalid;
  };

  // Pilz: the lap as pilz_arcs CIRC arcs (interim point on each arc). Each arc is planned from
  // where the previous one ended and the results are joined.
  const auto planPilzLap = [&](double direction, moveit_msgs::msg::RobotTrajectory& out) {
    move_group.setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group.setPlannerId("CIRC");
    moveit::core::RobotState arc_start(*robot_state);
    const double arc = direction * 2.0 * M_PI / pilz_arcs;
    bool ok = true;
    out = moveit_msgs::msg::RobotTrajectory();
    const auto t0 = std::chrono::steady_clock::now();
    for (int k = 1; k <= pilz_arcs && ok; ++k)
    {
      const double theta_mid = start_theta + (k - 0.5) * arc;
      const double theta_end = start_theta + k * arc;
      const auto goal = circle.tipPose(theta_end, fixed_orientation ? start_theta : theta_end);
      const auto interim = circle.tipPose(theta_mid, fixed_orientation ? start_theta : theta_mid);

      shape_msgs::msg::SolidPrimitive point;
      point.type = shape_msgs::msg::SolidPrimitive::SPHERE;
      point.dimensions = { 0.0001 };
      moveit_msgs::msg::PositionConstraint interim_constraint;
      interim_constraint.header.frame_id = frame;
      interim_constraint.link_name = tip_link;
      interim_constraint.constraint_region.primitives.push_back(point);
      interim_constraint.constraint_region.primitive_poses.push_back(interim);
      interim_constraint.weight = 1.0;
      moveit_msgs::msg::Constraints path_constraints;
      path_constraints.name = "interim";
      path_constraints.position_constraints.push_back(interim_constraint);

      move_group.setStartState(arc_start);
      move_group.setPathConstraints(path_constraints);
      move_group.setPoseTarget(goal, tip_link);
      MoveGroup::Plan arc_plan;
      if (move_group.plan(arc_plan) != moveit::core::MoveItErrorCode::SUCCESS)
      {
        RCLCPP_INFO(logger, "Pilz CIRC, %s: arc %d of %d could not be planned",
                    direction > 0 ? "counter-clockwise" : "clockwise", k, pilz_arcs);
        ok = false;
        break;
      }
      const auto& points = arc_plan.trajectory.joint_trajectory.points;
      if (k == 1)
      {
        out = arc_plan.trajectory;
      }
      else
      {
        const rclcpp::Duration offset(out.joint_trajectory.points.back().time_from_start);
        for (std::size_t j = 1; j < points.size(); ++j)  // first point repeats the previous arc's last
        {
          auto point_j = points[j];
          point_j.time_from_start = rclcpp::Duration(point_j.time_from_start) + offset;
          out.joint_trajectory.points.push_back(point_j);
        }
      }
      arc_start.setJointGroupPositions(group, points.back().positions);
      arc_start.update();
    }
    move_group.clearPathConstraints();
    move_group.clearPoseTargets();
    move_group.setStartStateToCurrentState();
    move_group.setPlanningPipelineId("");
    move_group.setPlannerId("");
    if (!ok)
      return false;
    const int invalid = countInvalid(out);
    RCLCPP_INFO(logger, "Pilz CIRC, %s: planned %d arcs in %.2f s, %d of %zu waypoints invalid",
                direction > 0 ? "counter-clockwise" : "clockwise", pilz_arcs,
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), invalid,
                out.joint_trajectory.points.size());
    return invalid == 0;
  };

  moveit_msgs::msg::RobotTrajectory path;
  bool planned = false;
  double best_fraction = 0.0;
  for (const double direction : { 1.0, -1.0 })
  {
    if (planner == "pilz_circ")
    {
      if (planPilzLap(direction, path))
      {
        planned = true;
        break;
      }
      continue;
    }
    move_group.setStartStateToCurrentState();
    auto lap = lapPoses(circle, start_theta, direction, num_waypoints, fixed_orientation);
    lap.erase(lap.begin());  // we are already at the first pose
    moveit_msgs::msg::RobotTrajectory candidate;
    moveit_msgs::msg::MoveItErrorCodes error;
    const double fraction = move_group.computeCartesianPath(lap, eef_step, candidate, true, &error);
    RCLCPP_INFO(logger, "Cartesian path, %s: %.1f %% of the rim achieved", direction > 0 ? "counter-clockwise" : "clockwise",
                100.0 * fraction);
    if (fraction > best_fraction)
    {
      best_fraction = fraction;
      path = candidate;
    }
    if (fraction >= 0.999)
    {
      planned = true;
      break;
    }
  }
  if (!planned)
  {
    if (planner == "cartesian")
      RCLCPP_ERROR(logger, "The rim cannot be planned without collisions in either direction (best %.1f %%). Try "
                           "another center, radius, tilt or orientation.", 100.0 * best_fraction);
    else
      RCLCPP_ERROR(logger, "The rim cannot be planned with Pilz CIRC without collisions in either direction. Try "
                           "another center, radius, tilt, orientation or pilz_arcs.");
    return finish(4);
  }

  // 3. The Cartesian path only contains positions, so time-parameterise it. Pilz output is timed.
  robot_trajectory::RobotTrajectory trajectory(move_group.getRobotModel(), group);
  trajectory.setRobotTrajectoryMsg(*robot_state, path);
  if (planner == "cartesian")
  {
    trajectory_processing::TimeOptimalTrajectoryGeneration totg(0.01, 0.05);
    if (!totg.computeTimeStamps(trajectory, velocity_scaling, acceleration_scaling))
    {
      RCLCPP_ERROR(logger, "Time parameterisation failed.");
      return finish(6);
    }
  }

  // How well does the planned tip path follow the circle?
  double max_radial_error = 0.0, max_plane_error = 0.0;
  for (std::size_t i = 0; i < trajectory.getWayPointCount(); ++i)
  {
    const Eigen::Vector3d p = trajectory.getWayPoint(i).getGlobalLinkTransform(tip_link).translation();
    max_radial_error = std::max(max_radial_error, std::abs((p - circle.center).norm() - radius));
    max_plane_error = std::max(max_plane_error, std::abs(circle.n.dot(p - circle.center)));
  }
  RCLCPP_INFO(logger, "Planned path: %zu points, %.1f s. Largest tip deviation from the sphere %.1f mm, from the "
                      "circle plane %.1f mm.",
              trajectory.getWayPointCount(), trajectory.getDuration(), 1000.0 * max_radial_error,
              1000.0 * max_plane_error);
  trajectory.getRobotTrajectoryMsg(path);

  // 4. Run it.
  MoveGroup::Plan plan;
  plan.trajectory = path;
  RCLCPP_INFO(logger, "Executing the rim trajectory...");
  if (move_group.execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
  {
    RCLCPP_ERROR(logger, "Executing the rim trajectory failed.");
    return finish(7);
  }

  const auto end = move_group.getCurrentPose(tip_link).pose;
  const double end_error =
      Eigen::Vector3d(end.position.x - start_pose.position.x, end.position.y - start_pose.position.y,
                      end.position.z - start_pose.position.z).norm();
  RCLCPP_INFO(logger, "Done. The tip ended %.1f mm from where it started.", 1000.0 * end_error);
  return finish(0);
}
