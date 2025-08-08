#include <view_saver/view_saver_node.hpp>


int main(int argc, char * argv[])
{
  const rclcpp::NodeOptions options;
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ViewSaver>());
  rclcpp::shutdown();
  return 0;
}
