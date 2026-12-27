#pragma once
// micro-ROS interface for the Shaker.
//
//   subscribes  shaker/cmd    std_msgs/Float32            vibration frequency in Hz, 0 = stop
//   publishes   shaker/state  std_msgs/Float64MultiArray  [state, fault, target Hz, measured Hz,
//                                                          bus voltage V, ODrive error bits]
//
// Float64 because the ODrive's 32-bit error flags don't fit exactly in a Float32.

#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/float64_multi_array.h>

#include "ros/ros_module.h"
#include "shaker/shaker.h"

class ShakerRos : public RosModule {
 public:
  struct Config {
    const char* cmdTopic;
    const char* stateTopic;
    uint32_t statePeriodMs;
  };

  ShakerRos(Shaker& shaker, const Config& cfg);

  const char* name() const override { return "shaker"; }
  size_t executorHandles() const override { return 1; }  // shaker/cmd subscription
  bool create(rcl_node_t* node, rclc_executor_t* executor) override;
  void destroy(rcl_node_t* node) override;
  void update(uint32_t nowMs) override;

 private:
  static constexpr size_t kStateFields = 6;

  static void onCmd(const void* msg, void* context);

  Shaker& shaker_;
  Config cfg_;

  rcl_subscription_t cmdSub_{};
  rcl_publisher_t statePub_{};
  bool cmdOk_ = false, stateOk_ = false;

  std_msgs__msg__Float32 cmdMsg_{};
  std_msgs__msg__Float64MultiArray stateMsg_{};
  double stateData_[kStateFields] = {};

  uint32_t lastStateMs_ = 0;
};
