// /obstacle_map/obstacles (racestack perception) -> /obstacles/circles for MPPI.
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "unicorn_obstacle_adapter/convert.hpp"

class ObstacleAdapter : public rclcpp::Node
{
public:
  ObstacleAdapter()
  : rclcpp::Node("obstacle_adapter")
  {
    const auto in = declare_parameter("input_topic", std::string("/obstacle_map/obstacles"));
    const auto out = declare_parameter("output_topic", std::string("/obstacles/circles"));
    frame_ = declare_parameter("map_frame", std::string("map"));
    min_diameter_ = declare_parameter("min_diameter", 0.30);
    include_dynamic_ = declare_parameter("include_dynamic", true);
    publisher_ = create_publisher<unicorn_mppi_msgs::msg::ObstacleCircles>(out, 10);
    subscription_ = create_subscription<ur_msgs::msg::ObstacleArray>(
      in, 10, [this](ur_msgs::msg::ObstacleArray::ConstSharedPtr m) {onObstacles(*m);});
    timer_ = create_wall_timer(
      std::chrono::seconds(5), [this, in]() {
        if (!received_) {
          RCLCPP_WARN(
            get_logger(), "nothing on %s: MPPI sees no obstacles (start the Obstacle map module)",
            in.c_str());
        }
        received_ = false;
      });
  }

private:
  void onObstacles(const ur_msgs::msg::ObstacleArray & m)
  {
    if (m.header.frame_id != frame_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "obstacles in frame '%s', not '%s': dropped",
        m.header.frame_id.c_str(), frame_.c_str());
      return;
    }
    received_ = true;
    publisher_->publish(unicorn_obstacle_adapter::toCircles(m, min_diameter_, include_dynamic_));
  }

  std::string frame_;
  double min_diameter_;
  bool include_dynamic_, received_{false};
  rclcpp::Publisher<unicorn_mppi_msgs::msg::ObstacleCircles>::SharedPtr publisher_;
  rclcpp::Subscription<ur_msgs::msg::ObstacleArray>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleAdapter>());
  rclcpp::shutdown();
  return 0;
}
