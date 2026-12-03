#include <stdio.h>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "kdl/tree.hpp"
#include "kdl/chain.hpp"
#include "kdl/frames.hpp"
#include "kdl/jntarray.hpp"
#include "kdl/chainiksolverpos_lma.hpp"
#include "kdl/chainfksolverpos_recursive.hpp"
#include "kdl_parser/kdl_parser.hpp"
#include <kdl/chainjnttojacsolver.hpp>
#include <Eigen/Dense>

#include "utils.h"

#include "kdl_arm_dynamixel_custom_interfaces/srv/command_cartesian_position.hpp"
#include "kdl_arm_dynamixel_custom_interfaces/srv/command_cartesian_velocity.hpp"


using std::placeholders::_1;
using std::placeholders::_2;

class ArmDynamixel : public rclcpp::Node
{
public:
  ArmDynamixel() : Node("armando_robot")
  {
    robot_description_received_  = false;

    // Subscribe to URDF
    robot_subscription_ = this->create_subscription<std_msgs::msg::String>(
      "robot_description",
      rclcpp::QoS(rclcpp::KeepLast(1))
        .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL),
      std::bind(&ArmDynamixel::robotDescriptionCallback, this, _1));

    position_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "joint_feedback",
      rclcpp::QoS(10),  // same as publisher
      std::bind(&ArmDynamixel::getPositionsCallback, this, _1));


    publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
      "joint_command", 
      10);

    server_ = this->create_service<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianPosition>("command_cartesian_position", std::bind(&ArmDynamixel::commandPositionServer, this, _1, _2));
    server_vel_ = this->create_service<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianVelocity>("command_cartesian_velocity", std::bind(&ArmDynamixel::commandVelocityServer, this, _1, _2));
    timestep_ = 0.01;
  }

  ~ArmDynamixel() {
  }

private:
  //!
  //! Construct KDL IK solver from URDF string
  void robotDescriptionCallback(const std::shared_ptr<std_msgs::msg::String> msg) {
    if(!robot_description_received_) {
      // Construct KDL tree from URDF
      const std::string urdf = msg->data;
      kdl_parser::treeFromString(urdf, tree_);
      // Print basic information about the tree
      RCLCPP_INFO(this->get_logger(), "Number of joints: %d", tree_.getNrOfJoints());
      RCLCPP_INFO(this->get_logger(), "Number of segments: %d", tree_.getNrOfSegments());
      // Get kinematic chain of the arm
      tree_.getChain("base_link", "wrist", chain_);
      RCLCPP_INFO(this->get_logger(), "Number of joints in the chain: %d", chain_.getNrOfJoints());
      // Create IK solver
      solver_ = std::make_unique<KDL::ChainIkSolverPos_LMA>(chain_, 1e-2, 10000, 1e-5);
      solver_d_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
      jacSol_ = new KDL::ChainJntToJacSolver(chain_);
      q_.resize(chain_.getNrOfJoints());
      present_positions_.resize(chain_.getNrOfJoints());

      robot_description_received_ = true;
    }
  }

  //!
  //! Read the current position of the robot (used for the initialization)
  void getPositionsCallback(const std::shared_ptr<sensor_msgs::msg::JointState> msg) {
    if (robot_description_received_ && !initial_positions_received_) {
      RCLCPP_INFO(this->get_logger(), "DESCRIPTION RECEIVED");
      for(int i = 0; i < chain_.getNrOfJoints(); i++) {
        present_positions_[i] = (double)msg->position[i];
        RCLCPP_INFO(this->get_logger(), "From callback: initial position of joint(%d): %f", i, present_positions_[i]);
      }

      for (int i = 0; i < chain_.getNrOfJoints(); i++) {
        q_(i) = present_positions_[i];  // directly in radians from topic
      }

      solver_d_->JntToCart(q_, frame_);
      RCLCPP_INFO(this->get_logger(), "Initial position: [%f, %f, %f]", float(frame_.p.x()), float(frame_.p.y()), float(frame_.p.z()));

      // Publish joint states
      sensor_msgs::msg::JointState joint_state_msg;
      joint_state_msg.header.stamp = this->now();
      joint_state_msg.name = {"j0", "j1", "j2", "j3"};
      joint_state_msg.position = {q_(0), q_(1), q_(2), q_(3)};
      publisher_->publish(joint_state_msg);  

      initial_positions_received_ = true;
    }
  } 

  void commandPositionServer(const std::shared_ptr<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianPosition::Request> request,
    std::shared_ptr<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianPosition::Response> response) {
      int error_code;
      if (!robot_description_received_) {
        RCLCPP_ERROR(this->get_logger(), "Can not use the service without the robot description");
        error_code = 90;
      } else {
        RCLCPP_INFO(this->get_logger(), "Position requested: [%f, %f, %f]", float(request->x), float(request->y), float(request->z));
        
        const KDL::Frame p_in(KDL::Vector(request->x, request->y, request->z));
        KDL::JntArray q_out(chain_.getNrOfJoints());

        // Run IK solver
        error_code = solver_->CartToJnt(q_, p_in, q_out);
        RCLCPP_INFO(this->get_logger(), "Solver error code: %s", solver_->strError(error_code));

        auto joint_state_msg = sensor_msgs::msg::JointState();

        RCLCPP_INFO(this->get_logger(), "Original required joint angles: %1f, %1f, %1f, %1f \n", q_out(0), q_out(1), q_out(2), q_out(3));

        // Joint limits copied from the urdf
        // Joint 0 has not been saturated because its limits depend on the configuration of the cable on the robot
        if (q_out(1) < 0.442) {
          q_out(1) =  0.442;
          RCLCPP_INFO(this->get_logger(), "Joint 1 is too low. Saturating to 0.442");
        } else if (q_out(1) > 4.7) {
          q_out(1) = 4.7;
          RCLCPP_INFO(this->get_logger(), "Joint 1 is too high. Saturating to 4.7");
        }  

        if (q_out(2) < 0.222){
          q_out(2) =  0.222;
          RCLCPP_INFO(this->get_logger(), "Joint 2 is too low. Saturating to 0.222");
        } else if (q_out(2) > 4.95) {
          q_out(2) = 4.95;
          RCLCPP_INFO(this->get_logger(), "Joint 2 is too high. Saturating to 4.95");
        }  

        if (q_out(3) < 0.222) {
          q_out(3) =  0.222;
          RCLCPP_INFO(this->get_logger(), "Joint 3 is too low. Saturating to 0.222");
        } else if (q_out(3) > 4.3) {
          q_out(3) = 4.3;
          RCLCPP_INFO(this->get_logger(), "Joint 3 is too low. Saturating to 4.3");
        }  

        // Publish joint states
        joint_state_msg.header.stamp = this->now();
        joint_state_msg.name = {"j0", "j1", "j2", "j3"};
        joint_state_msg.position = {q_out(0), q_out(1), q_out(2), q_out(3)};
        publisher_->publish(joint_state_msg);    

        q_ = q_out;      

        RCLCPP_INFO(this->get_logger(), "Required Joint Angles: %1f, %1f, %1f, %1f \n", q_(0), q_(1), q_(2), q_(3));

        solver_d_->JntToCart(q_, frame_);
        RCLCPP_INFO(this->get_logger(), "Position reached: [%f, %f, %f]", float(frame_.p.x()), float(frame_.p.y()), float(frame_.p.z()));
      }
      response->error_code = error_code;
    }

  void commandVelocityServer(const std::shared_ptr<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianVelocity::Request> request,
    std::shared_ptr<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianVelocity::Response> response) {
      int error_code;
      if (!robot_description_received_) {
        RCLCPP_ERROR(this->get_logger(), "Can not use the service without the robot description");
        error_code = 90;
      } else {
        RCLCPP_INFO(this->get_logger(), "Velocity requested: [%f, %f, %f]", float(request->x_vel), float(request->y_vel), float(request->z_vel));
        
        KDL::JntArray q_out(chain_.getNrOfJoints());
        Eigen::Matrix<double, 4, 1> eigen_q_out, eigen_q;
        KDL::Jacobian s_J_f(chain_.getNrOfJoints());

        Eigen::Matrix<double, 3, 1> cartvel; 
        cartvel << Eigen::Vector3d(request->x_vel, request->y_vel, request->z_vel);

        int err = jacSol_->JntToJac(q_, s_J_f); 
        if (err != 0) {
            std::cout << "Error code: " << err << std::endl;
        };

        Eigen::Matrix<double, 3, 4> Eigen_s_J_f;
        Eigen_s_J_f << s_J_f(0, 0), s_J_f(0, 1), s_J_f(0, 2), s_J_f(0, 3),
          s_J_f(1, 0), s_J_f(1, 1), s_J_f(1, 2), s_J_f(1, 3),
          s_J_f(2, 0), s_J_f(2, 1), s_J_f(2, 2), s_J_f(2, 3);

        Eigen::Matrix<double, 4, 1> eigen_q_out_dot = pseudoinverse(Eigen_s_J_f)*cartvel;

        eigen_q(0) = q_(0);
        eigen_q(1) = q_(1);
        eigen_q(2) = q_(2);
        eigen_q(3) = q_(3);

        eigen_q_out(0) = eigen_q(0) + timestep_*eigen_q_out_dot(0);
        eigen_q_out(1) = eigen_q(1) + timestep_*eigen_q_out_dot(1);
        eigen_q_out(2) = eigen_q(2) + timestep_*eigen_q_out_dot(2);
        eigen_q_out(3) = eigen_q(3) + timestep_*eigen_q_out_dot(3);

        q_out(0) = eigen_q_out(0);
        q_out(1) = eigen_q_out(1);
        q_out(2) = eigen_q_out(2);
        q_out(3) = eigen_q_out(3);

        auto joint_state_msg = sensor_msgs::msg::JointState();

        RCLCPP_INFO(this->get_logger(), "Original required joint angles: %1f, %1f, %1f, %1f \n", q_out(0), q_out(1), q_out(2), q_out(3));

        // Joint limits copied from the urdf
        // Joint 0 has not been saturated because its limits depend on the configuration of the cable on the robot
        if (q_out(1) < 0.442) {
          q_out(1) =  0.442;
          RCLCPP_INFO(this->get_logger(), "Joint 1 is too low. Saturating to 0.442");
        } else if (q_out(1) > 4.7) {
          q_out(1) = 4.7;
          RCLCPP_INFO(this->get_logger(), "Joint 1 is too high. Saturating to 4.7");
        }  

        if (q_out(2) < 0.222){
          q_out(2) =  0.222;
          RCLCPP_INFO(this->get_logger(), "Joint 2 is too low. Saturating to 0.222");
        } else if (q_out(2) > 4.95) {
          q_out(2) = 4.95;
          RCLCPP_INFO(this->get_logger(), "Joint 2 is too high. Saturating to 4.95");
        }  

        if (q_out(3) < 0.222) {
          q_out(3) =  0.222;
          RCLCPP_INFO(this->get_logger(), "Joint 3 is too low. Saturating to 0.222");
        } else if (q_out(3) > 4.3) {
          q_out(3) = 4.3;
          RCLCPP_INFO(this->get_logger(), "Joint 3 is too low. Saturating to 4.3");
        }  

        // Publish joint states
        joint_state_msg.header.stamp = this->now();
        joint_state_msg.name = {"j0", "j1", "j2", "j3"};
        joint_state_msg.position = {q_out(0), q_out(1), q_out(2), q_out(3)};
        publisher_->publish(joint_state_msg);    

        q_ = q_out;      

        RCLCPP_INFO(this->get_logger(), "Required Joint Angles: %1f, %1f, %1f, %1f \n", q_(0), q_(1), q_(2), q_(3));

        solver_d_->JntToCart(q_, frame_);
        RCLCPP_INFO(this->get_logger(), "Position reached: [%f, %f, %f]", float(frame_.p.x()), float(frame_.p.y()), float(frame_.p.z()));
      }
      response->error_code = error_code;
    }

  // Class members
  double timestep_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr position_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;  
  rclcpp::Service<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianPosition>::SharedPtr server_;
  rclcpp::Service<kdl_arm_dynamixel_custom_interfaces::srv::CommandCartesianVelocity>::SharedPtr server_vel_;
  KDL::Tree tree_;
  KDL::Chain chain_;
  KDL::JntArray q_;
  KDL::Frame frame_;
  KDL::ChainJntToJacSolver* jacSol_;
  std::unique_ptr<KDL::ChainIkSolverPos_LMA> solver_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> solver_d_;
  bool robot_description_received_, initial_positions_received_;
  std::vector<double> present_positions_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmDynamixel>());
  rclcpp::shutdown();
  return 0;
}
