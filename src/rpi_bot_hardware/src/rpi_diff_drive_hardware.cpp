#include "rpi_bot_hardware/rpi_diff_drive_hardware.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

#if RPI_BOT_HAS_LGPIO
#include <lgpio.h>
#endif

namespace rpi_bot_hardware
{
namespace
{

constexpr double kDutyDeadband = 1e-4;

std::string trim_copy(const std::string & input)
{
  const auto first = input.find_first_not_of(" \t\r\n");
  if (first == std::string::npos)
  {
    return "";
  }
  const auto last = input.find_last_not_of(" \t\r\n");
  return input.substr(first, last - first + 1);
}

std::string to_lower_copy(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return value;
}

bool parse_strict_int(const std::string & raw, int & out)
{
  const std::string text = trim_copy(raw);
  if (text.empty())
  {
    return false;
  }
  try
  {
    std::size_t pos = 0;
    const long parsed = std::stol(text, &pos, 10);
    if (pos != text.size())
    {
      return false;
    }
    if (parsed < std::numeric_limits<int>::min() || parsed > std::numeric_limits<int>::max())
    {
      return false;
    }
    out = static_cast<int>(parsed);
    return true;
  }
  catch (const std::exception &)
  {
    return false;
  }
}

bool has_interface(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces,
  const std::string & name)
{
  return std::any_of(
    interfaces.begin(), interfaces.end(),
    [&name](const hardware_interface::InterfaceInfo & iface) { return iface.name == name; });
}

bool contains_case_insensitive(const std::string & haystack, const std::string & needle)
{
  return to_lower_copy(haystack).find(to_lower_copy(needle)) != std::string::npos;
}

}  // namespace

RpiDiffDriveHardware::~RpiDiffDriveHardware()
{
  safe_stop_and_release();
}

hardware_interface::CallbackReturn RpiDiffDriveHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  left_wheel_ = WheelConfig{};
  right_wheel_ = WheelConfig{};
  left_state_ = WheelState{};
  right_state_ = WheelState{};
  left_cmd_vel_ = 0.0;
  right_cmd_vel_ = 0.0;
  chip_handle_ = -1;
  claimed_pins_.clear();
  is_active_ = false;
  mock_warned_ = false;

  if (!resolve_joints() || !parse_parameters() || !resolve_pin_config())
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

bool RpiDiffDriveHardware::resolve_joints()
{
  if (info_.joints.size() != 2)
  {
    RCLCPP_ERROR(
      get_logger(),
      "Expected exactly 2 joints in URDF <ros2_control>, got %zu",
      info_.joints.size());
    return false;
  }

  const auto & hw_params = info_.hardware_parameters;
  std::size_t left_idx = 0;
  std::size_t right_idx = 1;

  const auto left_name_it = hw_params.find("left_wheel_joint");
  const auto right_name_it = hw_params.find("right_wheel_joint");
  if (left_name_it != hw_params.end() || right_name_it != hw_params.end())
  {
    if (left_name_it == hw_params.end() || right_name_it == hw_params.end())
    {
      RCLCPP_ERROR(
        get_logger(),
        "Both 'left_wheel_joint' and 'right_wheel_joint' must be set if either is specified");
      return false;
    }
    const std::string left_name = trim_copy(left_name_it->second);
    const std::string right_name = trim_copy(right_name_it->second);
    bool found_left = false;
    bool found_right = false;
    for (std::size_t i = 0; i < info_.joints.size(); ++i)
    {
      if (info_.joints[i].name == left_name)
      {
        left_idx = i;
        found_left = true;
      }
      else if (info_.joints[i].name == right_name)
      {
        right_idx = i;
        found_right = true;
      }
    }
    if (!found_left || !found_right || left_idx == right_idx)
    {
      RCLCPP_ERROR(
        get_logger(),
        "Could not match left_wheel_joint='%s' and right_wheel_joint='%s' to URDF joints",
        left_name.c_str(), right_name.c_str());
      return false;
    }
  }
  else
  {
    const bool j0_left = contains_case_insensitive(info_.joints[0].name, "left");
    const bool j1_left = contains_case_insensitive(info_.joints[1].name, "left");
    const bool j0_right = contains_case_insensitive(info_.joints[0].name, "right");
    const bool j1_right = contains_case_insensitive(info_.joints[1].name, "right");

    if (j0_left && j1_right && !j1_left && !j0_right)
    {
      left_idx = 0;
      right_idx = 1;
    }
    else if (j1_left && j0_right && !j0_left && !j1_right)
    {
      left_idx = 1;
      right_idx = 0;
    }
    else
    {
      RCLCPP_INFO(
        get_logger(),
        "Mapping joint[0]='%s' to left wheel and joint[1]='%s' to right wheel",
        info_.joints[0].name.c_str(), info_.joints[1].name.c_str());
    }
  }

  auto bind_joint = [this](const hardware_interface::ComponentInfo & joint, WheelConfig & wheel) -> bool
  {
    if (!has_interface(joint.command_interfaces, hardware_interface::HW_IF_VELOCITY))
    {
      RCLCPP_ERROR(
        get_logger(), "Joint '%s' is missing required '%s' command interface",
        joint.name.c_str(), hardware_interface::HW_IF_VELOCITY);
      return false;
    }
    if (!has_interface(joint.state_interfaces, hardware_interface::HW_IF_POSITION) ||
      !has_interface(joint.state_interfaces, hardware_interface::HW_IF_VELOCITY))
    {
      RCLCPP_ERROR(
        get_logger(), "Joint '%s' must define both '%s' and '%s' state interfaces",
        joint.name.c_str(), hardware_interface::HW_IF_POSITION,
        hardware_interface::HW_IF_VELOCITY);
      return false;
    }
    wheel.joint_name = joint.name;
    wheel.pos_state_if = joint.name + "/" + hardware_interface::HW_IF_POSITION;
    wheel.vel_state_if = joint.name + "/" + hardware_interface::HW_IF_VELOCITY;
    wheel.vel_cmd_if = joint.name + "/" + hardware_interface::HW_IF_VELOCITY;
    return true;
  };

  return bind_joint(info_.joints[left_idx], left_wheel_) &&
         bind_joint(info_.joints[right_idx], right_wheel_);
}

bool RpiDiffDriveHardware::parse_parameters()
{
  const auto & hw_params = info_.hardware_parameters;

  const auto driver_it = hw_params.find("driver_type");
  const std::string driver_str =
    driver_it != hw_params.end() ? trim_copy(driver_it->second) : "in1_in2_pwm";
  if (driver_str == "in1_in2_pwm")
  {
    driver_type_ = DriverType::IN1_IN2_PWM;
  }
  else if (driver_str == "l298n_dual_pwm")
  {
    driver_type_ = DriverType::L298N_DUAL_PWM;
  }
  else if (driver_str == "bts7960_dual_pwm")
  {
    driver_type_ = DriverType::BTS7960_DUAL_PWM;
  }
  else
  {
    RCLCPP_ERROR(
      get_logger(),
      "Invalid driver_type '%s' (expected 'in1_in2_pwm', 'l298n_dual_pwm', or 'bts7960_dual_pwm')",
      driver_str.c_str());
    return false;
  }

  gpio_chip_ = -1;
  if (const auto it = hw_params.find("gpio_chip"); it != hw_params.end())
  {
    if (!parse_strict_int(it->second, gpio_chip_) || gpio_chip_ < -1)
    {
      RCLCPP_ERROR(
        get_logger(), "Invalid gpio_chip '%s' (expected integer >= -1)",
        it->second.c_str());
      return false;
    }
  }

  pwm_frequency_ = 1000;
  if (const auto it = hw_params.find("pwm_frequency"); it != hw_params.end())
  {
    if (!parse_strict_int(it->second, pwm_frequency_) || pwm_frequency_ <= 0)
    {
      RCLCPP_ERROR(
        get_logger(), "Invalid pwm_frequency '%s' (expected positive integer)",
        it->second.c_str());
      return false;
    }
    if (pwm_frequency_ > 10000)
    {
      RCLCPP_WARN(
        get_logger(),
        "pwm_frequency=%d Hz exceeds typical lgpio lgTxPwm range (<= 10000 Hz)",
        pwm_frequency_);
    }
  }

  max_wheel_rad_s_ = 15.0;
  if (const auto it = hw_params.find("max_wheel_rad_s"); it != hw_params.end())
  {
    try
    {
      max_wheel_rad_s_ = hardware_interface::stod(trim_copy(it->second));
    }
    catch (const std::exception &)
    {
      RCLCPP_ERROR(
        get_logger(), "Invalid max_wheel_rad_s '%s'", it->second.c_str());
      return false;
    }
    if (!std::isfinite(max_wheel_rad_s_) || max_wheel_rad_s_ <= 0.0)
    {
      RCLCPP_ERROR(
        get_logger(), "max_wheel_rad_s must be finite and > 0 (got %f)",
        max_wheel_rad_s_);
      return false;
    }
  }

  mock_gpio_ = false;
  if (const auto it = hw_params.find("mock_gpio"); it != hw_params.end())
  {
    const std::string val = to_lower_copy(trim_copy(it->second));
    if (val == "1")
    {
      mock_gpio_ = true;
    }
    else if (val == "0")
    {
      mock_gpio_ = false;
    }
    else
    {
      try
      {
        mock_gpio_ = hardware_interface::parse_bool(val);
      }
      catch (const std::exception &)
      {
        RCLCPP_ERROR(
          get_logger(), "Invalid mock_gpio '%s' (expected bool)", it->second.c_str());
        return false;
      }
    }
  }

  return true;
}

bool RpiDiffDriveHardware::resolve_pin_config()
{
  const auto & hw_params = info_.hardware_parameters;

  auto get_required_pin = [&](const std::string & key, int & out) -> bool
  {
    const auto it = hw_params.find(key);
    if (it == hw_params.end())
    {
      RCLCPP_ERROR(get_logger(), "Missing required pin parameter '%s'", key.c_str());
      return false;
    }
    if (!parse_strict_int(it->second, out) || out < 0)
    {
      RCLCPP_ERROR(
        get_logger(), "Invalid pin value for '%s': '%s' (expected integer >= 0)",
        key.c_str(), it->second.c_str());
      return false;
    }
    return true;
  };

  auto get_optional_pin = [&](const std::string & key, int default_val, int & out) -> bool
  {
    const auto it = hw_params.find(key);
    if (it == hw_params.end())
    {
      out = default_val;
      return true;
    }
    if (!parse_strict_int(it->second, out) || out < -1)
    {
      RCLCPP_ERROR(
        get_logger(), "Invalid pin value for '%s': '%s' (expected integer >= -1)",
        key.c_str(), it->second.c_str());
      return false;
    }
    return true;
  };

  auto get_pin_with_fallback = [&](
    const std::string & primary, const std::string & fallback, int & out) -> bool
  {
    if (hw_params.find(primary) != hw_params.end())
    {
      return get_required_pin(primary, out);
    }
    if (hw_params.find(fallback) != hw_params.end())
    {
      return get_required_pin(fallback, out);
    }
    RCLCPP_ERROR(
      get_logger(), "Missing required pin parameter '%s' (or fallback '%s')",
      primary.c_str(), fallback.c_str());
    return false;
  };

  if (driver_type_ == DriverType::IN1_IN2_PWM)
  {
    if (!get_required_pin("left_in1_pin", left_wheel_.pin_a) ||
      !get_required_pin("left_in2_pin", left_wheel_.pin_b) ||
      !get_required_pin("left_pwm_pin", left_wheel_.pwm_pin) ||
      !get_required_pin("right_in1_pin", right_wheel_.pin_a) ||
      !get_required_pin("right_in2_pin", right_wheel_.pin_b) ||
      !get_required_pin("right_pwm_pin", right_wheel_.pwm_pin))
    {
      return false;
    }
  }
  else if (driver_type_ == DriverType::L298N_DUAL_PWM)
  {
    if (!get_required_pin("left_in1_pin", left_wheel_.pin_a) ||
      !get_required_pin("left_in2_pin", left_wheel_.pin_b) ||
      !get_required_pin("right_in1_pin", right_wheel_.pin_a) ||
      !get_required_pin("right_in2_pin", right_wheel_.pin_b))
    {
      return false;
    }
    left_wheel_.pwm_pin = -1;
    right_wheel_.pwm_pin = -1;
  }
  else
  {
    if (!get_pin_with_fallback("left_rpwm_pin", "left_in1_pin", left_wheel_.pin_a) ||
      !get_pin_with_fallback("left_lpwm_pin", "left_in2_pin", left_wheel_.pin_b) ||
      !get_pin_with_fallback("right_rpwm_pin", "right_in1_pin", right_wheel_.pin_a) ||
      !get_pin_with_fallback("right_lpwm_pin", "right_in2_pin", right_wheel_.pin_b))
    {
      return false;
    }
    left_wheel_.pwm_pin = -1;
    right_wheel_.pwm_pin = -1;
  }

  if (!get_optional_pin("left_en_pin", -1, left_wheel_.en_pin) ||
    !get_optional_pin("right_en_pin", -1, right_wheel_.en_pin))
  {
    return false;
  }

  // Ensure driving pins do not collide with each other or with enable pins.
  // Enable pins may share a single GPIO (e.g. TB6612 STBY).
  std::set<int> drive_pins;
  auto register_drive_pin = [&](int pin) -> bool
  {
    if (pin < 0)
    {
      return true;
    }
    if (!drive_pins.insert(pin).second)
    {
      RCLCPP_ERROR(get_logger(), "Duplicate GPIO pin assignment detected for pin %d", pin);
      return false;
    }
    return true;
  };

  if (!register_drive_pin(left_wheel_.pin_a) || !register_drive_pin(left_wheel_.pin_b) ||
    !register_drive_pin(left_wheel_.pwm_pin) || !register_drive_pin(right_wheel_.pin_a) ||
    !register_drive_pin(right_wheel_.pin_b) || !register_drive_pin(right_wheel_.pwm_pin))
  {
    return false;
  }

  if ((left_wheel_.en_pin >= 0 && drive_pins.count(left_wheel_.en_pin) > 0) ||
    (right_wheel_.en_pin >= 0 && drive_pins.count(right_wheel_.en_pin) > 0))
  {
    RCLCPP_ERROR(get_logger(), "Enable pin collides with a motor drive/PWM pin");
    return false;
  }

  return true;
}

bool RpiDiffDriveHardware::use_mock_gpio() const noexcept
{
#if RPI_BOT_HAS_LGPIO
  return mock_gpio_;
#else
  return true;
#endif
}

bool RpiDiffDriveHardware::open_gpio_chip()
{
#if RPI_BOT_HAS_LGPIO
  if (gpio_chip_ >= 0)
  {
    chip_handle_ = lgGpiochipOpen(gpio_chip_);
    if (chip_handle_ < 0)
    {
      RCLCPP_ERROR(
        get_logger(), "Failed to open /dev/gpiochip%d (lgpio error %d)",
        gpio_chip_, chip_handle_);
      chip_handle_ = -1;
      return false;
    }
    lgChipInfo_t chip_info{};
    if (lgGpioGetChipInfo(chip_handle_, &chip_info) == 0)
    {
      RCLCPP_INFO(
        get_logger(), "Opened /dev/gpiochip%d (name='%s', label='%s', lines=%u)",
        gpio_chip_, chip_info.name, chip_info.label,
        static_cast<unsigned int>(chip_info.lines));
    }
    return true;
  }

  // Auto-detect Raspberry Pi 5 RP1 controller across /dev/gpiochip0..9
  for (int dev = 0; dev <= 9; ++dev)
  {
    const int handle = lgGpiochipOpen(dev);
    if (handle < 0)
    {
      continue;
    }
    lgChipInfo_t chip_info{};
    if (lgGpioGetChipInfo(handle, &chip_info) == 0)
    {
      const std::string_view label(chip_info.label);
      const std::string_view name(chip_info.name);
      if (label.find("pinctrl-rp1") != std::string_view::npos ||
        name.find("pinctrl-rp1") != std::string_view::npos)
      {
        chip_handle_ = handle;
        RCLCPP_INFO(
          get_logger(),
          "Auto-detected RP1 GPIO chip /dev/gpiochip%d (name='%s', label='%s', lines=%u)",
          dev, chip_info.name, chip_info.label, static_cast<unsigned int>(chip_info.lines));
        return true;
      }
    }
    lgGpiochipClose(handle);
  }

  // Fallback to chip 4 (classic RPi5 RP1) then chip 0
  constexpr std::array<int, 2> kFallbackChips = {4, 0};
  for (const int dev : kFallbackChips)
  {
    const int handle = lgGpiochipOpen(dev);
    if (handle >= 0)
    {
      chip_handle_ = handle;
      RCLCPP_WARN(
        get_logger(),
        "Could not detect 'pinctrl-rp1' across /dev/gpiochip0..9; falling back to /dev/gpiochip%d",
        dev);
      return true;
    }
  }

  RCLCPP_ERROR(
    get_logger(), "Failed to open any GPIO chip via auto-detect or fallback (4, 0)");
  return false;
#else
  return true;
#endif
}

bool RpiDiffDriveHardware::claim_output_pin(int pin)
{
  if (pin < 0)
  {
    return true;
  }
  if (std::find(claimed_pins_.begin(), claimed_pins_.end(), pin) != claimed_pins_.end())
  {
    // Shared enable pins (e.g. left_en_pin == right_en_pin) are only claimed once.
    return true;
  }
#if RPI_BOT_HAS_LGPIO
  const int rc = lgGpioClaimOutput(chip_handle_, 0, pin, 0);
  if (rc < 0)
  {
    RCLCPP_ERROR(
      get_logger(), "Failed to claim GPIO pin %d as output (lgpio error %d)", pin, rc);
    return false;
  }
  claimed_pins_.push_back(pin);
  return true;
#else
  claimed_pins_.push_back(pin);
  return true;
#endif
}

void RpiDiffDriveHardware::release_gpio() noexcept
{
#if RPI_BOT_HAS_LGPIO
  if (chip_handle_ >= 0)
  {
    for (const int pin : claimed_pins_)
    {
      lgGpioFree(chip_handle_, pin);
    }
    lgGpiochipClose(chip_handle_);
    chip_handle_ = -1;
  }
#endif
  claimed_pins_.clear();
}

void RpiDiffDriveHardware::safe_stop_and_release() noexcept
{
  is_active_ = false;
  left_cmd_vel_ = 0.0;
  right_cmd_vel_ = 0.0;
  left_state_.velocity = 0.0;
  right_state_.velocity = 0.0;
  stop_all_motors();
  set_enable_pins(false);
  release_gpio();
}

void RpiDiffDriveHardware::set_enable_pins(bool enable) noexcept
{
  if (use_mock_gpio())
  {
    return;
  }
#if RPI_BOT_HAS_LGPIO
  if (chip_handle_ < 0)
  {
    return;
  }
  const int level = enable ? 1 : 0;
  if (left_wheel_.en_pin >= 0)
  {
    lgGpioWrite(chip_handle_, left_wheel_.en_pin, level);
  }
  if (right_wheel_.en_pin >= 0 && right_wheel_.en_pin != left_wheel_.en_pin)
  {
    lgGpioWrite(chip_handle_, right_wheel_.en_pin, level);
  }
#else
  (void)enable;
#endif
}

void RpiDiffDriveHardware::stop_wheel(const WheelConfig & wheel) noexcept
{
  if (use_mock_gpio())
  {
    return;
  }
#if RPI_BOT_HAS_LGPIO
  if (chip_handle_ < 0)
  {
    return;
  }
  if (driver_type_ == DriverType::IN1_IN2_PWM)
  {
    if (wheel.pwm_pin >= 0)
    {
      lgTxPwm(chip_handle_, wheel.pwm_pin, 0.0f, 0.0f, 0, 0);
      lgGpioWrite(chip_handle_, wheel.pwm_pin, 0);
    }
    if (wheel.pin_a >= 0)
    {
      lgGpioWrite(chip_handle_, wheel.pin_a, 0);
    }
    if (wheel.pin_b >= 0)
    {
      lgGpioWrite(chip_handle_, wheel.pin_b, 0);
    }
  }
  else
  {
    if (wheel.pin_a >= 0)
    {
      lgTxPwm(chip_handle_, wheel.pin_a, 0.0f, 0.0f, 0, 0);
      lgGpioWrite(chip_handle_, wheel.pin_a, 0);
    }
    if (wheel.pin_b >= 0)
    {
      lgTxPwm(chip_handle_, wheel.pin_b, 0.0f, 0.0f, 0, 0);
      lgGpioWrite(chip_handle_, wheel.pin_b, 0);
    }
  }
#else
  (void)wheel;
#endif
}

void RpiDiffDriveHardware::stop_all_motors() noexcept
{
  stop_wheel(left_wheel_);
  stop_wheel(right_wheel_);
}

bool RpiDiffDriveHardware::drive_wheel(const WheelConfig & wheel, double normalized_duty) noexcept
{
  if (use_mock_gpio())
  {
    return true;
  }
#if RPI_BOT_HAS_LGPIO
  if (chip_handle_ < 0)
  {
    return false;
  }

  const double clamped_duty = std::clamp(normalized_duty, -1.0, 1.0);
  if (std::abs(clamped_duty) <= kDutyDeadband)
  {
    stop_wheel(wheel);
    return true;
  }

  const float freq = static_cast<float>(pwm_frequency_);
  const float duty_pct = static_cast<float>(std::clamp(std::abs(clamped_duty) * 100.0, 0.0, 100.0));
  const bool forward = clamped_duty > 0.0;

  if (driver_type_ == DriverType::IN1_IN2_PWM)
  {
    // Clear the inactive direction pin before asserting the active one.
    const int rc1 = lgGpioWrite(chip_handle_, forward ? wheel.pin_b : wheel.pin_a, 0);
    const int rc2 = lgGpioWrite(chip_handle_, forward ? wheel.pin_a : wheel.pin_b, 1);
    const int rc3 = lgTxPwm(chip_handle_, wheel.pwm_pin, freq, duty_pct, 0, 0);
    return rc1 >= 0 && rc2 >= 0 && rc3 >= 0;
  }

  // Dual-PWM H-bridge (l298n_dual_pwm / bts7960_dual_pwm): stop opposite PWM pin first to prevent
  // simultaneous IN1/IN2 or RPWM/LPWM assertion.
  const int active_pwm = forward ? wheel.pin_a : wheel.pin_b;
  const int inactive_pwm = forward ? wheel.pin_b : wheel.pin_a;
  const int rc1 = lgTxPwm(chip_handle_, inactive_pwm, 0.0f, 0.0f, 0, 0);
  const int rc2 = lgGpioWrite(chip_handle_, inactive_pwm, 0);
  const int rc3 = lgTxPwm(chip_handle_, active_pwm, freq, duty_pct, 0, 0);
  return rc1 >= 0 && rc2 >= 0 && rc3 >= 0;
#else
  (void)wheel;
  (void)normalized_duty;
  return true;
#endif
}

hardware_interface::CallbackReturn RpiDiffDriveHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  left_state_ = WheelState{};
  right_state_ = WheelState{};
  left_cmd_vel_ = 0.0;
  right_cmd_vel_ = 0.0;
  is_active_ = false;

  if (use_mock_gpio())
  {
    if (!mock_warned_)
    {
      RCLCPP_WARN(
        get_logger(),
        "Running RpiDiffDriveHardware in dry-run/mock GPIO mode "
        "(RPI_BOT_HAS_LGPIO=%d, mock_gpio=%s); no physical GPIO pins will be driven",
        RPI_BOT_HAS_LGPIO, mock_gpio_ ? "true" : "false");
      mock_warned_ = true;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  release_gpio();
  if (!open_gpio_chip())
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  const bool claimed =
    claim_output_pin(left_wheel_.pin_a) && claim_output_pin(left_wheel_.pin_b) &&
    claim_output_pin(left_wheel_.pwm_pin) && claim_output_pin(left_wheel_.en_pin) &&
    claim_output_pin(right_wheel_.pin_a) && claim_output_pin(right_wheel_.pin_b) &&
    claim_output_pin(right_wheel_.pwm_pin) && claim_output_pin(right_wheel_.en_pin);

  if (!claimed)
  {
    release_gpio();
    return hardware_interface::CallbackReturn::ERROR;
  }

  stop_all_motors();
  set_enable_pins(false);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RpiDiffDriveHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  left_cmd_vel_ = 0.0;
  right_cmd_vel_ = 0.0;
  stop_all_motors();
  set_enable_pins(true);
  is_active_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RpiDiffDriveHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  is_active_ = false;
  left_cmd_vel_ = 0.0;
  right_cmd_vel_ = 0.0;
  left_state_.velocity = 0.0;
  right_state_.velocity = 0.0;
  stop_all_motors();
  set_enable_pins(false);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RpiDiffDriveHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  safe_stop_and_release();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RpiDiffDriveHardware::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  safe_stop_and_release();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RpiDiffDriveHardware::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  safe_stop_and_release();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type RpiDiffDriveHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  const double dt = period.seconds();
  if (is_active_ && std::isfinite(dt) && dt > 0.0)
  {
    left_state_.position += left_cmd_vel_ * dt;
    right_state_.position += right_cmd_vel_ * dt;
    left_state_.velocity = left_cmd_vel_;
    right_state_.velocity = right_cmd_vel_;
  }
  else
  {
    left_state_.velocity = 0.0;
    right_state_.velocity = 0.0;
  }

  set_state(left_wheel_.pos_state_if, left_state_.position);
  set_state(left_wheel_.vel_state_if, left_state_.velocity);
  set_state(right_wheel_.pos_state_if, right_state_.position);
  set_state(right_wheel_.vel_state_if, right_state_.velocity);
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RpiDiffDriveHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!is_active_)
  {
    left_cmd_vel_ = 0.0;
    right_cmd_vel_ = 0.0;
    stop_all_motors();
    return hardware_interface::return_type::OK;
  }

  auto sanitize_and_clamp = [this](double raw_cmd) -> double
  {
    if (!std::isfinite(raw_cmd))
    {
      return 0.0;
    }
    return std::clamp(raw_cmd, -max_wheel_rad_s_, max_wheel_rad_s_);
  };

  left_cmd_vel_ = sanitize_and_clamp(get_command(left_wheel_.vel_cmd_if));
  right_cmd_vel_ = sanitize_and_clamp(get_command(right_wheel_.vel_cmd_if));

  const double left_duty = left_cmd_vel_ / max_wheel_rad_s_;
  const double right_duty = right_cmd_vel_ / max_wheel_rad_s_;

  if (!drive_wheel(left_wheel_, left_duty) || !drive_wheel(right_wheel_, right_duty))
  {
    RCLCPP_ERROR(get_logger(), "GPIO write error while driving wheel motors; stopping outputs");
    stop_all_motors();
    return hardware_interface::return_type::ERROR;
  }

  return hardware_interface::return_type::OK;
}

}  // namespace rpi_bot_hardware

PLUGINLIB_EXPORT_CLASS(
  rpi_bot_hardware::RpiDiffDriveHardware, hardware_interface::SystemInterface)
