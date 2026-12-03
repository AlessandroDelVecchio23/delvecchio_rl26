#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include "sensor_msgs/msg/joint_state.hpp"


using namespace std::chrono_literals;

class InitialPosPublisher : public rclcpp::Node
{
  public:
    InitialPosPublisher()
    : Node("initial_pos_publisher")
    {
      // this->declare_parameter("initial_pos_j0", 0.332556);
      // this->declare_parameter("initial_pos_j1", 1.248887);
      // this->declare_parameter("initial_pos_j2", 4.102293);
      // this->declare_parameter("initial_pos_j3", 2.627729);
      this->declare_parameter("initial_pos_j0", 0.0);
      this->declare_parameter("initial_pos_j1", 0.0);
      this->declare_parameter("initial_pos_j2", 0.0);
      this->declare_parameter("initial_pos_j3", 0.0);

      initial_pos_j0_ = this->get_parameter("initial_pos_j0").as_double();
      initial_pos_j1_ = this->get_parameter("initial_pos_j1").as_double();
      initial_pos_j2_ = this->get_parameter("initial_pos_j2").as_double();
      initial_pos_j3_ = this->get_parameter("initial_pos_j3").as_double();

      publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_feedback", 10);      
      timer_ = this->create_wall_timer(
      500ms, std::bind(&InitialPosPublisher::timer_callback, this));
    }

  private:
    void timer_callback()
    {
      sensor_msgs::msg::JointState joint_state_msg;
      joint_state_msg.name = {"j0", "j1", "j2", "j3"};
      joint_state_msg.position.resize(4);
      joint_state_msg.position[0] = initial_pos_j0_;
      joint_state_msg.position[1] = initial_pos_j1_;
      joint_state_msg.position[2] = initial_pos_j2_;
      joint_state_msg.position[3] = initial_pos_j3_;

      joint_state_msg.header.stamp = this->now();
      publisher_->publish(joint_state_msg);  
    }
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
    double initial_pos_j0_;
    double initial_pos_j1_;
    double initial_pos_j2_;
    double initial_pos_j3_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<InitialPosPublisher>());
  rclcpp::shutdown();
  return 0;
}