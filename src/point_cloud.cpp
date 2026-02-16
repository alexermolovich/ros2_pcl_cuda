#include <rclcpp/rclcpp.hpp>
#include "point_cloud_cuda/point_cloud_generation.hpp"
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<PointCloudGeneratorCuda>();

  RCLCPP_INFO(node->get_logger(), "Starting PointCloudGeneratorCuda node...");

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}