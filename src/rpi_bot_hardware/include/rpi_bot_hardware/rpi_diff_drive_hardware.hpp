#ifndef RPI_BOT_HARDWARE__RPI_DIFF_DRIVE_HARDWARE_HPP_
#define RPI_BOT_HARDWARE__RPI_DIFF_DRIVE_HARDWARE_HPP_

#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace rpi_bot_hardware
{

/**
 * @brief ros2_control SystemInterface for differential-drive robots on Raspberry Pi via lgpio.
 *
 * Supports dual-H-bridge drivers using direction + PWM ("in1_in2_pwm", e.g. L298N / TB6612FNG),
 * dual-PWM L298N wiring with ENA/ENB jumpers on ("l298n_dual_pwm"), and dual-PWM half-bridge
 * drivers ("bts7960_dual_pwm", e.g. BTS7960 / IBT-2), with open-loop wheel position integration
 * when wheel encoders are absent.
 */
class RpiDiffDriveHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RpiDiffDriveHardware)

  RpiDiffDriveHardware() = default;
  ~RpiDiffDriveHardware() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum class DriverType
  {
    IN1_IN2_PWM,
    L298N_DUAL_PWM,
    BTS7960_DUAL_PWM
  };

  struct WheelConfig
  {
    std::string joint_name;
    std::string pos_state_if;
    std::string vel_state_if;
    std::string vel_cmd_if;
    // in1_in2_pwm: pin_a=in1, pin_b=in2, pwm_pin=pwm
    // l298n_dual_pwm: pin_a=in1, pin_b=in2, pwm_pin=-1
    // bts7960_dual_pwm: pin_a=rpwm, pin_b=lpwm, pwm_pin=-1
    int pin_a{-1};
    int pin_b{-1};
    int pwm_pin{-1};
    int en_pin{-1};
  };

  struct WheelState
  {
    double position{0.0};
    double velocity{0.0};
  };

  bool parse_parameters();
  bool resolve_joints();
  bool resolve_pin_config();
  bool open_gpio_chip();
  bool claim_output_pin(int pin);
  void release_gpio() noexcept;
  void safe_stop_and_release() noexcept;
  void set_enable_pins(bool enable) noexcept;
  void stop_wheel(const WheelConfig & wheel) noexcept;
  void stop_all_motors() noexcept;
  bool drive_wheel(const WheelConfig & wheel, double normalized_duty) noexcept;
  bool use_mock_gpio() const noexcept;

  DriverType driver_type_{DriverType::IN1_IN2_PWM};
  int gpio_chip_{-1};
  int pwm_frequency_{1000};
  double max_wheel_rad_s_{15.0};
  bool mock_gpio_{false};

  WheelConfig left_wheel_;
  WheelConfig right_wheel_;
  WheelState left_state_;
  WheelState right_state_;
  double left_cmd_vel_{0.0};
  double right_cmd_vel_{0.0};

  int chip_handle_{-1};
  std::vector<int> claimed_pins_;
  bool is_active_{false};
  bool mock_warned_{false};
};

}  // namespace rpi_bot_hardware

#endif  // RPI_BOT_HARDWARE__RPI_DIFF_DRIVE_HARDWARE_HPP_
