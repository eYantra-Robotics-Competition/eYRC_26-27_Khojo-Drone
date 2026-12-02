#include <chrono>
#include <memory>

#include "rc_msgs/srv/command_bool.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class Swift_Pico : public rclcpp::Node
{
public:
  Swift_Pico() : Node("pico_controller")
  {
    client = this->create_client<rc_msgs::srv::CommandBool>("/drone/cmd/arming");
    while (!client->wait_for_service(1s)) {
      RCLCPP_INFO(this->get_logger(), "Arming service not available, waiting again,,,,");
    }

    auto request = std::make_shared<rc_msgs::srv::CommandBool::Request>();
    request->value = true;

    auto result = client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result) ==
        rclcpp::FutureReturnCode::SUCCESS)
    {
      RCLCPP_INFO(this->get_logger(), "%s", result.get()->data.c_str());
    }
  }

private:
  rclcpp::Client<rc_msgs::srv::CommandBool>::SharedPtr client;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Swift_Pico>());
  rclcpp::shutdown();
  return 0;
}
