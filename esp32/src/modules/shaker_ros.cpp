#include "modules/shaker_ros.h"

ShakerRos::ShakerRos(Shaker& shaker, const Config& cfg) : shaker_(shaker), cfg_(cfg) {
  stateMsg_.data.data = stateData_;
  stateMsg_.data.size = kStateFields;
  stateMsg_.data.capacity = kStateFields;
}

bool ShakerRos::create(rcl_node_t* node, rclc_executor_t* executor) {
  cmdSub_ = rcl_get_zero_initialized_subscription();
  if (rclc_subscription_init_default(&cmdSub_, node,
                                     ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
                                     cfg_.cmdTopic) != RCL_RET_OK)
    return false;
  cmdOk_ = true;

  if (rclc_executor_add_subscription_with_context(executor, &cmdSub_, &cmdMsg_, &ShakerRos::onCmd,
                                                  this, ON_NEW_DATA) != RCL_RET_OK)
    return false;

  statePub_ = rcl_get_zero_initialized_publisher();
  if (rclc_publisher_init_default(&statePub_, node,
                                  ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
                                  cfg_.stateTopic) != RCL_RET_OK)
    return false;
  stateOk_ = true;
  return true;
}

void ShakerRos::destroy(rcl_node_t* node) {
  if (cmdOk_) (void)rcl_subscription_fini(&cmdSub_, node);
  if (stateOk_) (void)rcl_publisher_fini(&statePub_, node);
  cmdOk_ = stateOk_ = false;
}

void ShakerRos::onCmd(const void* msg, void* context) {
  const auto* cmd = static_cast<const std_msgs__msg__Float32*>(msg);
  static_cast<ShakerRos*>(context)->shaker_.setFrequency(cmd->data);
}

void ShakerRos::update(uint32_t nowMs) {
  if (nowMs - lastStateMs_ < cfg_.statePeriodMs) return;
  lastStateMs_ = nowMs;

  const ShakerStatus s = shaker_.status();
  stateData_[0] = static_cast<double>(s.state);
  stateData_[1] = static_cast<double>(s.fault);
  stateData_[2] = s.target;
  stateData_[3] = s.measured;
  stateData_[4] = s.busVoltage;
  stateData_[5] = s.odriveError;
  (void)rcl_publish(&statePub_, &stateMsg_, nullptr);
}
