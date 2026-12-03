#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <Eigen/Dense>
#include "kdl_arm_dynamixel_custom_interfaces/srv/command_cartesian_position.hpp"
#include "kdl_arm_dynamixel_custom_interfaces/srv/command_cartesian_velocity.hpp"


using namespace std::chrono_literals;

struct TrajectoryPoint {
  Eigen::Vector3d pos;
  Eigen::Vector3d vel;
  Eigen::Vector3d acc;
};

class TrajectoryPublisher : public rclcpp::Node
{
public:
  TrajectoryPublisher(const Eigen::Vector3d& start, const Eigen::Vector3d& goal)
  : Node("trajectory_publisher"),
    current_pos_(start),
    goal_(goal)
  {
    this->declare_parameter<bool>("control_velocity", false);
    CONTROL_VELOCITY = this->get_parameter("control_velocity").as_bool();

    // Create client for service
    client_ = this->create_client<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianPosition>("/command_cartesian_position");
    client_velocity_ = this->create_client<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianVelocity>("/command_cartesian_velocity");

    while (!client_->wait_for_service(1s)) {
      RCLCPP_INFO(this->get_logger(), "Waiting for /command_cartesian_position service...");
    }

    // Trajectory parameters
    traj_duration_ = 5.0;   // total trajectory time [s]
    acc_duration_  = 1.0;   // acceleration time [s]

    start_time_ = this->now();
    timer_ = this->create_wall_timer(10ms, std::bind(&TrajectoryPublisher::timerCallback, this));

    RCLCPP_INFO(this->get_logger(),
                "Starting trajectory from (%.2f, %.2f, %.2f) to (%.2f, %.2f, %.2f)",
                current_pos_[0], current_pos_[1], current_pos_[2],
                goal_[0], goal_[1], goal_[2]);
  }

private:
  void timerCallback()
  {
    double t = (this->now() - start_time_).seconds();

    if (t > traj_duration_) {
      RCLCPP_INFO(this->get_logger(), "Trajectory complete.");
      rclcpp::shutdown();
      return;
    }

    TrajectoryPoint p = computeTrajectory(t);

    if (CONTROL_VELOCITY) {
        auto request = std::make_shared<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianVelocity::Request>();
        request->x = p.pos[0];
        request->y = p.pos[1];
        request->z = p.pos[2];
        request->x_vel = p.vel[0];
        request->y_vel = p.vel[1];
        request->z_vel = p.vel[2];
        client_velocity_->async_send_request(request);
        RCLCPP_INFO(this->get_logger(), "Sent velocity: [%.3f, %.3f, %.3f]", p.vel[0], p.vel[1], p.vel[2]);
    } else {
        auto request = std::make_shared<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianPosition::Request>();
        request->x = p.pos[0];
        request->y = p.pos[1];
        request->z = p.pos[2];
        client_->async_send_request(request);
        RCLCPP_INFO(this->get_logger(), "Sent position: [%.3f, %.3f, %.3f]", p.pos[0], p.pos[1], p.pos[2]);
    }

  }

  // --- Trapezoidal interpolation (adapted from KDLPlanner::compute_trajectory) ---
  TrajectoryPoint computeTrajectory(double time)
  {
    TrajectoryPoint traj;

    Eigen::Vector3d ddot_traj_c = -1.0 / (std::pow(acc_duration_, 2) - traj_duration_ * acc_duration_) *
                                  (goal_ - current_pos_);

    if (time <= acc_duration_) {
      traj.pos = current_pos_ + 0.5 * ddot_traj_c * std::pow(time, 2);
      traj.vel = ddot_traj_c * time;
      traj.acc = ddot_traj_c;
    }
    else if (time <= traj_duration_ - acc_duration_) {
      traj.pos = current_pos_ + ddot_traj_c * acc_duration_ * (time - acc_duration_ / 2.0);
      traj.vel = ddot_traj_c * acc_duration_;
      traj.acc = Eigen::Vector3d::Zero();
    }
    else {
      traj.pos = goal_ - 0.5 * ddot_traj_c * std::pow(traj_duration_ - time, 2);
      traj.vel = ddot_traj_c * (traj_duration_ - time);
      traj.acc = -ddot_traj_c;
    }

    return traj;
  }

  // --- Members ---
  Eigen::Vector3d current_pos_;
  Eigen::Vector3d goal_;
  double traj_duration_;
  double acc_duration_;
  bool CONTROL_VELOCITY;

  rclcpp::Client<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianPosition>::SharedPtr client_;
  rclcpp::Client<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianVelocity>::SharedPtr client_velocity_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  if (argc < 7) {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
                 "Usage: ros2 run <pkg> trajectory_publisher x0 y0 z0 x1 y1 z1");
    return 1;
  }

  double x0 = atof(argv[1]);
  double y0 = atof(argv[2]);
  double z0 = atof(argv[3]);
  double x1 = atof(argv[4]);
  double y1 = atof(argv[5]);
  double z1 = atof(argv[6]);

  Eigen::Vector3d start(x0, y0, z0);
  Eigen::Vector3d goal(x1, y1, z1);

  auto node = std::make_shared<TrajectoryPublisher>(start, goal);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
