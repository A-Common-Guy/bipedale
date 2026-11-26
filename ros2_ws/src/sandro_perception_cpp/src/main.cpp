// height_profile: the node alone in its process, as sandro_perception's
// Python executable of the same name.

#include <cstdlib>
#include <memory>
#include <string>

#include <rclcpp/experimental/executors/events_executor/events_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "sandro_perception_cpp/height_profile_node.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<sandro_perception::HeightProfileNode>();
  // SANDRO_EXECUTOR=events takes rclcpp's events executor (experimental in
  // Jazzy) instead of the single-threaded one, as the Python node's switch.
  const char *choice = std::getenv("SANDRO_EXECUTOR");
  if (choice != nullptr && std::string(choice) == "events") {
    rclcpp::experimental::executors::EventsExecutor executor;
    executor.add_node(node);
    executor.spin();
  } else {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
  }
  rclcpp::shutdown();
  return 0;
}
