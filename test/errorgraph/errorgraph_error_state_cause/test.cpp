#include <rclcpp/rclcpp.hpp>

#include <mrs_uav_testing/test_generic.h>

#include <mrs_lib/service_client_handler.h>
#include <mrs_msgs/msg/errorgraph_element_array.hpp>
#include <mrs_msgs/msg/errorgraph_error.hpp>
#include <mrs_msgs/msg/estimation_diagnostics.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <algorithm>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

// gps_garmin loses its rangefinder and gets it back (gps_baro is the active estimator):
// the errorgraph must show why gps_garmin is not running, and be clean afterwards

using mrs_msgs::msg::ErrorgraphError;

class Tester : public mrs_uav_testing::TestGeneric {

public:
  Tester();

  bool test(void);

private:
  std::mutex                                          mtx_;
  std::map<std::string, std::vector<ErrorgraphError>> errors_; // last errors of the EstimationManager's components
  std::vector<std::string>                            switchable_estimators_;

  rclcpp::Subscription<mrs_msgs::msg::ErrorgraphElementArray>::SharedPtr sub_errors_;
  rclcpp::Subscription<mrs_msgs::msg::EstimationDiagnostics>::SharedPtr  sub_diagnostics_;

  mrs_lib::ServiceClientHandler<std_srvs::srv::SetBool> sch_toggle_range_;

  bool toggleRange(const bool enable);
  bool waitFor(const std::string &what, const double timeout, const std::function<bool()> &condition);

  // call with mtx_ locked
  bool isRunning();
  bool isWaitingForAltitude();
  bool hasAltitudeError(const std::string &text);
};

Tester::Tester() : mrs_uav_testing::TestGeneric() {

  sub_errors_ = node_->create_subscription<mrs_msgs::msg::ErrorgraphElementArray>("/uav1/errors", 100,
                                                                                  [this](const mrs_msgs::msg::ErrorgraphElementArray::SharedPtr msg) {
                                                                                    std::scoped_lock lck(mtx_);
                                                                                    for (const auto &element : msg->elements) {
                                                                                      if (element.source_node.node == "EstimationManager") {
                                                                                        errors_[element.source_node.component] = element.errors;
                                                                                      }
                                                                                    }
                                                                                  });

  sub_diagnostics_ = node_->create_subscription<mrs_msgs::msg::EstimationDiagnostics>("/uav1/estimation_manager/diagnostics", 10,
                                                                                      [this](const mrs_msgs::msg::EstimationDiagnostics::SharedPtr msg) {
                                                                                        std::scoped_lock lck(mtx_);
                                                                                        switchable_estimators_ = msg->switchable_state_estimators;
                                                                                      });

  sch_toggle_range_ = mrs_lib::ServiceClientHandler<std_srvs::srv::SetBool>(node_, "/uav1/estimation_manager/gps_garmin/alt_garmin/pos_garmin/toggle_range");
}

bool Tester::toggleRange(const bool enable) {

  auto request  = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = enable;

  const auto response = sch_toggle_range_.callSync(request);

  if (!response || !response.value()->success) {
    RCLCPP_ERROR(node_->get_logger(), "FAILED: could not %s the range", enable ? "enable" : "disable");
    return false;
  }

  return true;
}

bool Tester::waitFor(const std::string &what, const double timeout, const std::function<bool()> &condition) {

  for (double t = 0; t < timeout && rclcpp::ok(); t += 0.1) {
    {
      std::scoped_lock lck(mtx_);
      if (condition()) {
        RCLCPP_INFO(node_->get_logger(), "%s after %.1f s", what.c_str(), t);
        return true;
      }
    }
    sleep(0.1);
  }

  std::scoped_lock lck(mtx_);

  RCLCPP_ERROR(node_->get_logger(), "FAILED: not '%s' within %.0f s, last errors:", what.c_str(), timeout);
  for (const auto &[component, errors] : errors_) {
    for (const auto &error : errors) {
      RCLCPP_ERROR(node_->get_logger(), "  %s: type %d '%s%s%s'", component.c_str(), error.type, error.description.c_str(), error.waited_for_topic.c_str(),
                   error.waited_for_node.component.c_str());
    }
  }

  return false;
}

bool Tester::isRunning() {
  return std::count(switchable_estimators_.begin(), switchable_estimators_.end(), "gps_garmin") && errors_.count("gps_garmin") &&
         errors_.count("gps_garmin/alt_garmin") && errors_.at("gps_garmin").empty() && errors_.at("gps_garmin/alt_garmin").empty();
}

bool Tester::isWaitingForAltitude() {
  return std::any_of(errors_["gps_garmin"].begin(), errors_["gps_garmin"].end(), [](const ErrorgraphError &error) {
    return error.type == ErrorgraphError::TYPE_WAITING_FOR_NODE && error.waited_for_node.node == "EstimationManager" &&
           error.waited_for_node.component == "gps_garmin/alt_garmin";
  });
}

bool Tester::hasAltitudeError(const std::string &text) {
  const auto &errors = errors_["gps_garmin/alt_garmin"];
  return std::any_of(errors.begin(), errors.end(),
                     [&text](const ErrorgraphError &error) { return error.type == ErrorgraphError::TYPE_GENERAL && error.description == text; });
}

bool Tester::test(void) {

  // includes the start of the whole system
  if (!waitFor("gps_garmin running without errors", 90.0, [this]() { return isRunning(); })) {
    return false;
  }

  // the errors are published at 1 Hz, let the ones from the start pass
  sleep(2.0);

  if (!toggleRange(false)) {
    return false;
  }

  if (!waitFor("gps_garmin waiting for alt_garmin", 30.0, [this]() { return isWaitingForAltitude(); })) {
    return false;
  }

  if (!toggleRange(true)) {
    return false;
  }

  // for 10 s
  if (!waitFor("pos_garmin waiting to be healthy", 20.0,
               [this]() { return isWaitingForAltitude() && hasAltitudeError("Correction pos_garmin recovered, waiting to be healthy"); })) {
    return false;
  }

  if (!waitFor("alt_garmin waiting to reinitialize", 30.0,
               [this]() { return isWaitingForAltitude() && hasAltitudeError("Corrections recovered, waiting to reinitialize"); })) {
    return false;
  }

  return waitFor("gps_garmin running without errors again", 40.0, [this]() { return isRunning(); });
}

int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);

  Tester tester;

  const bool test_result = tester.test();

  tester.sleep(2.0);

  std::cout << "Test: reporting test results" << std::endl;

  tester.reportTestResult(test_result);

  tester.join();
}
