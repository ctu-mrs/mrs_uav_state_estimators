#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>

#include <mrs_uav_testing/test_generic.h>

#include <mrs_msgs/msg/errorgraph_element_array.hpp>

#include <mutex>
#include <set>
#include <string>

using namespace std::chrono_literals;

// the estimators report through EstimationManager's ErrorPublisher: one publisher, their elements next to "main"

class Tester : public mrs_uav_testing::TestGeneric {

public:
  Tester() : mrs_uav_testing::TestGeneric() {
    sub_errors_ = node_->create_subscription<mrs_msgs::msg::ErrorgraphElementArray>(
        "/uav1/errors", 100, [this](const mrs_msgs::msg::ErrorgraphElementArray::SharedPtr msg) { errorsCallback(msg); });
  }

  bool test(void);

private:
  rclcpp::Subscription<mrs_msgs::msg::ErrorgraphElementArray>::SharedPtr sub_errors_;

  std::mutex            errors_mtx_;
  std::set<std::string> seen_;
  std::set<std::string> estimator_components_; // seen in an array with "main"

  void errorsCallback(const mrs_msgs::msg::ErrorgraphElementArray::SharedPtr msg);
};

void Tester::errorsCallback(const mrs_msgs::msg::ErrorgraphElementArray::SharedPtr msg) {

  bool has_main = false;

  {
    std::scoped_lock lck(errors_mtx_);
    for (const auto &element : msg->elements) {
      seen_.insert(element.source_node.node + "." + element.source_node.component + " (array of " + std::to_string(msg->elements.size()) + ")");
    }
  }

  for (const auto &element : msg->elements) {
    if (element.source_node.node == "EstimationManager" && element.source_node.component == "main") {
      has_main = true;
    }
  }

  if (!has_main) {
    return;
  }

  std::scoped_lock lck(errors_mtx_);

  for (const auto &element : msg->elements) {
    if (element.source_node.node == "EstimationManager" && element.source_node.component != "main") {
      estimator_components_.insert(element.source_node.component);
    }
  }
}

bool Tester::test(void) {

  const std::string uav_name = "uav1";

  {
    auto [uhopt, message] = getUAVHandler(uav_name);

    if (!uhopt) {
      RCLCPP_ERROR(node_->get_logger(), "Failed obtain handler for '%s': '%s'", uav_name.c_str(), message.c_str());
      return false;
    }
  }

  // the estimators start after the UAV handler is ready
  bool estimators_seen = false;

  for (int i = 0; i < 300 && !estimators_seen; i++) {
    sleep(0.1);
    std::scoped_lock lck(errors_mtx_);
    estimators_seen = !estimator_components_.empty();
  }

  bool result = true;

  {
    std::scoped_lock lck(errors_mtx_);

    for (const auto &s : seen_) {
      RCLCPP_INFO(node_->get_logger(), "seen on /uav1/errors: %s", s.c_str());
    }

    if (!estimators_seen) {
      RCLCPP_ERROR(node_->get_logger(), "no estimator component published together with EstimationManager.main within 30 s");
      result = false;
    }
  }

  size_t estimation_manager_publishers = 0;

  for (const auto &info : node_->get_publishers_info_by_topic("/uav1/errors")) {
    RCLCPP_INFO(node_->get_logger(), "publisher on /uav1/errors: '%s/%s'", info.node_namespace().c_str(), info.node_name().c_str());
    if (info.node_name() == "estimation_manager" && info.node_namespace() == "/uav1") {
      estimation_manager_publishers++;
    }
  }

  if (estimation_manager_publishers != 1) {
    RCLCPP_ERROR(node_->get_logger(), "estimation_manager has %lu publishers on /uav1/errors, expected 1", estimation_manager_publishers);
    result = false;
  }

  return result;
}

int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);

  bool test_result = true;

  Tester tester;

  test_result &= tester.test();

  tester.sleep(2.0);

  std::cout << "Test: reporting test results" << std::endl;

  tester.reportTestResult(test_result);

  tester.join();
}
