#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
// 使用当前 Humble 头文件名，避免旧 .h 包装器的弃用诊断。
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "go1_standing_controller/pd.hpp"

namespace go1_standing_controller
{
using Result = controller_interface::CallbackReturn;
using Message = std_msgs::msg::Float64MultiArray;
struct Command {std::vector<double> data; double stamp;};

class StandingController : public controller_interface::ControllerInterface
{
public:
  Result on_init() override
  {
    try {
      auto_declare<std::vector<std::string>>("joints", {});
      for (const auto * key : {"kp", "kd", "lower", "upper", "effort_limits"}) {
        auto_declare<std::vector<double>>(key, {});
      }
      for (const auto * key : {"effort_slew", "command_timeout", "protection_damping",
        "protection_effort", "state_rate"}) {auto_declare<double>(key, 0.0);}
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", ex.what()); return Result::ERROR;
    }
    return Result::SUCCESS;
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {return interfaces({"effort"});}
  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {return interfaces({"position", "velocity"});}

  Result on_configure(const rclcpp_lifecycle::State &) override
  {
    names_ = get_node()->get_parameter("joints").as_string_array();
    const auto n = names_.size();
    kp_ = array("kp"); kd_ = array("kd"); lower_ = array("lower"); upper_ = array("upper");
    limits_ = array("effort_limits");
    if (n != 12) {return Result::ERROR;}
    for (const auto * a : {&kp_, &kd_, &lower_, &upper_, &limits_}) {
      if (a->size() != n || !std::all_of(a->begin(), a->end(), [](double v) {return std::isfinite(v);})) {
        RCLCPP_ERROR(get_node()->get_logger(), "PD 参数必须包含 12 个有限数值"); return Result::ERROR;
      }
    }
    slew_ = number("effort_slew"); timeout_ = number("command_timeout");
    damping_ = number("protection_damping"); protection_ = number("protection_effort");
    state_period_ = 1.0/number("state_rate");
    // 非有限标量也必须拒绝，避免零发布频率变成无穷大的采样周期。
    for (double v : {slew_, timeout_, state_period_, damping_, protection_}) {
      if (!std::isfinite(v)) {return Result::ERROR;}
    }
    if (!(slew_ > 0 && timeout_ > 0 && state_period_ > 0 && damping_ >= 0 && protection_ > 0)) {return Result::ERROR;}
    for (size_t i = 0; i < n; ++i) {
      if (!(lower_[i] < upper_[i] && limits_[i] > 0 && kp_[i] >= 0 && kd_[i] >= 0)) {return Result::ERROR;}
    }
    output_.assign(n, 0.0);
    subscription_ = get_node()->create_subscription<Message>("~/commands", 1,
      [this](const Message::SharedPtr msg) {receive(msg);});
    publisher_ = get_node()->create_publisher<Message>("~/state", 10);
    state_ = std::make_unique<realtime_tools::RealtimePublisher<Message>>(publisher_);
    state_->msg_.data.resize(2+2*n);
    return Result::SUCCESS;
  }

  Result on_activate(const rclcpp_lifecycle::State &) override
  {
    command_.writeFromNonRT(std::shared_ptr<Command>{});
    std::fill(output_.begin(), output_.end(), 0.0);
    last_state_ = 0.0;
    return Result::SUCCESS;
  }

  Result on_deactivate(const rclcpp_lifecycle::State &) override
  {
    // 停止或切换控制器时必须清零，不能保留上一时刻的承重力矩。
    for (auto & interface : command_interfaces_) {interface.set_value(0.0);}
    return Result::SUCCESS;
  }

  controller_interface::return_type update(const rclcpp::Time & time,
    const rclcpp::Duration & period) override
  {
    const auto command = *command_.readFromRT();
    const double now = time.seconds();
    // 仿真时间回退时继续报告看门狗状态，旧指令由 stale() 判为失效。
    if (now < last_state_) {last_state_ = now-state_period_;}
    const bool fresh = command && !stale(now, command->stamp, timeout_);
    const bool active = fresh && command->data[0] == 1.0;
    const bool publish = now-last_state_ >= state_period_ && state_->trylock();
    if (publish) {state_->msg_.data[0] = now; state_->msg_.data[1] = active ? 1.0 : (fresh ? 0.0 : -1.0);}
    for (size_t i = 0; i < names_.size(); ++i) {
      const double q = state_interfaces_[2*i].get_value();
      const double dq = state_interfaces_[2*i+1].get_value();
      // 兼容阶段 4 的 25 项协议；行走可追加 12 项期望关节速度。
      const double desired_velocity = active && command->data.size() == 37 ? command->data[25+i] : 0.0;
      const double raw = active ? pd_effort(std::clamp(command->data[1+i], lower_[i], upper_[i]),
        q, dq-desired_velocity, command->data[13+i], kp_[i], kd_[i]) : std::clamp(-damping_*dq, -protection_, protection_);
      output_[i] = limited_effort(raw, output_[i], limits_[i], slew_, period.seconds());
      command_interfaces_[i].set_value(output_[i]);
      if (publish) {state_->msg_.data[2+i] = raw; state_->msg_.data[14+i] = output_[i];}
    }
    if (publish) {last_state_ = now; state_->unlockAndPublish();}
    return controller_interface::return_type::OK;
  }

private:
  controller_interface::InterfaceConfiguration interfaces(std::vector<std::string> types) const
  {
    controller_interface::InterfaceConfiguration result;
    result.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto & name : names_) {for (const auto & type : types) {result.names.push_back(name+"/"+type);}}
    return result;
  }
  std::vector<double> array(const std::string & key) const
  {
    auto values = get_node()->get_parameter(key).as_double_array();
    if (values.size() == 3) {
      const auto triplet = values;
      for (int leg = 1; leg < 4; ++leg) {values.insert(values.end(), triplet.begin(), triplet.end());}
    }
    return values;
  }
  double number(const std::string & key) const {return get_node()->get_parameter(key).as_double();}
  void receive(const Message::SharedPtr & msg)
  {
    // 输入协议：[启用PD标志, 12关节目标, 12前馈力矩]；拒绝缺项和非有限值。
    if ((msg->data.size() != 25 && msg->data.size() != 37) || (msg->data[0] != 0.0 && msg->data[0] != 1.0) ||
      !std::all_of(msg->data.begin(), msg->data.end(), [](double v) {return std::isfinite(v);})) {
      RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, "站立指令无效"); return;
    }
    command_.writeFromNonRT(std::make_shared<Command>(Command{msg->data, get_node()->now().seconds()}));
  }
  std::vector<std::string> names_;
  std::vector<double> kp_, kd_, lower_, upper_, limits_, output_;
  double slew_{}, timeout_{}, damping_{}, protection_{}, state_period_{}, last_state_{};
  realtime_tools::RealtimeBuffer<std::shared_ptr<Command>> command_;
  rclcpp::Subscription<Message>::SharedPtr subscription_;
  rclcpp::Publisher<Message>::SharedPtr publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Message>> state_;
};
}  // namespace go1_standing_controller
PLUGINLIB_EXPORT_CLASS(go1_standing_controller::StandingController, controller_interface::ControllerInterface)
