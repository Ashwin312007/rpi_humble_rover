#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hardware_interface/types/lifecycle_state_names.hpp"
#include "hardware_interface/types/resource_manager_params.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace
{

constexpr char kPluginLookupName[] = "rpi_bot_hardware/RpiDiffDriveHardware";

hardware_interface::ComponentInfo make_wheel_joint(const std::string & name)
{
  hardware_interface::ComponentInfo joint;
  joint.name = name;
  joint.type = "joint";

  hardware_interface::InterfaceInfo vel_cmd;
  vel_cmd.name = hardware_interface::HW_IF_VELOCITY;
  joint.command_interfaces.push_back(vel_cmd);

  hardware_interface::InterfaceInfo pos_state;
  pos_state.name = hardware_interface::HW_IF_POSITION;
  joint.state_interfaces.push_back(pos_state);

  hardware_interface::InterfaceInfo vel_state;
  vel_state.name = hardware_interface::HW_IF_VELOCITY;
  joint.state_interfaces.push_back(vel_state);

  return joint;
}

hardware_interface::HardwareInfo make_valid_in1_in2_info()
{
  hardware_interface::HardwareInfo info;
  info.name = "rpi_diff_drive";
  info.type = "system";
  info.hardware_plugin_name = kPluginLookupName;
  info.hardware_parameters = {
    {"driver_type", "in1_in2_pwm"},
    {"gpio_chip", "-1"},
    {"pwm_frequency", "1000"},
    {"max_wheel_rad_s", "10.0"},
    {"left_in1_pin", "17"},
    {"left_in2_pin", "27"},
    {"left_pwm_pin", "12"},
    {"right_in1_pin", "22"},
    {"right_in2_pin", "23"},
    {"right_pwm_pin", "13"},
    {"left_en_pin", "25"},
    {"right_en_pin", "25"},
    {"mock_gpio", "true"},
  };
  info.joints.push_back(make_wheel_joint("left_wheel_joint"));
  info.joints.push_back(make_wheel_joint("right_wheel_joint"));
  return info;
}

}  // namespace

TEST(RpiDiffDriveHardwareTest, PluginlibDiscoveryAndCreation)
{
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
    "hardware_interface", "hardware_interface::SystemInterface");

  const auto classes = loader.getDeclaredClasses();
  EXPECT_NE(std::find(classes.begin(), classes.end(), kPluginLookupName), classes.end());

  auto hw = loader.createUniqueInstance(kPluginLookupName);
  ASSERT_NE(hw, nullptr);
}

TEST(RpiDiffDriveHardwareTest, OnInitValidationAndDriverModes)
{
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
    "hardware_interface", "hardware_interface::SystemInterface");

  // Valid in1_in2_pwm config with shared STBY/EN pin
  {
    auto hw = loader.createUniqueInstance(kPluginLookupName);
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = make_valid_in1_in2_info();
    EXPECT_EQ(hw->on_init(params), hardware_interface::CallbackReturn::SUCCESS);
  }

  // Valid l298n_dual_pwm using in1/in2 pins without pwm_pin or en_pin
  {
    auto hw = loader.createUniqueInstance(kPluginLookupName);
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = make_valid_in1_in2_info();
    params.hardware_info.hardware_parameters = {
      {"driver_type", "l298n_dual_pwm"},
      {"left_in1_pin", "17"},
      {"left_in2_pin", "27"},
      {"right_in1_pin", "22"},
      {"right_in2_pin", "23"},
      {"mock_gpio", "true"},
    };
    EXPECT_EQ(hw->on_init(params), hardware_interface::CallbackReturn::SUCCESS);
  }

  // Missing required pin in l298n_dual_pwm mode
  {
    auto hw = loader.createUniqueInstance(kPluginLookupName);
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = make_valid_in1_in2_info();
    params.hardware_info.hardware_parameters = {
      {"driver_type", "l298n_dual_pwm"},
      {"left_in1_pin", "17"},
      {"left_in2_pin", "27"},
      {"right_in1_pin", "22"},
      {"mock_gpio", "true"},
    };
    EXPECT_EQ(hw->on_init(params), hardware_interface::CallbackReturn::ERROR);
  }

  // Duplicate pin collision in l298n_dual_pwm mode
  {
    auto hw = loader.createUniqueInstance(kPluginLookupName);
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = make_valid_in1_in2_info();
    params.hardware_info.hardware_parameters = {
      {"driver_type", "l298n_dual_pwm"},
      {"left_in1_pin", "17"},
      {"left_in2_pin", "27"},
      {"right_in1_pin", "17"},
      {"right_in2_pin", "23"},
      {"mock_gpio", "true"},
    };
    EXPECT_EQ(hw->on_init(params), hardware_interface::CallbackReturn::ERROR);
  }

  // Valid bts7960_dual_pwm using dedicated rpwm/lpwm names
  {
    auto hw = loader.createUniqueInstance(kPluginLookupName);
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = make_valid_in1_in2_info();
    params.hardware_info.hardware_parameters = {
      {"driver_type", "bts7960_dual_pwm"},
      {"left_rpwm_pin", "12"},
      {"left_lpwm_pin", "13"},
      {"right_rpwm_pin", "18"},
      {"right_lpwm_pin", "19"},
      {"left_en_pin", "5"},
      {"right_en_pin", "6"},
      {"mock_gpio", "true"},
    };
    EXPECT_EQ(hw->on_init(params), hardware_interface::CallbackReturn::SUCCESS);
  }

  // Valid bts7960_dual_pwm falling back to in1/in2 names
  {
    auto hw = loader.createUniqueInstance(kPluginLookupName);
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = make_valid_in1_in2_info();
    params.hardware_info.hardware_parameters = {
      {"driver_type", "bts7960_dual_pwm"},
      {"left_in1_pin", "12"},
      {"left_in2_pin", "13"},
      {"right_in1_pin", "18"},
      {"right_in2_pin", "19"},
      {"mock_gpio", "true"},
    };
    EXPECT_EQ(hw->on_init(params), hardware_interface::CallbackReturn::SUCCESS);
  }

  // Invalid driver_type
  {
    auto hw = loader.createUniqueInstance(kPluginLookupName);
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = make_valid_in1_in2_info();
    params.hardware_info.hardware_parameters["driver_type"] = "bogus_driver";
    EXPECT_EQ(hw->on_init(params), hardware_interface::CallbackReturn::ERROR);
  }

  // Missing required PWM pin in in1_in2_pwm mode
  {
    auto hw = loader.createUniqueInstance(kPluginLookupName);
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = make_valid_in1_in2_info();
    params.hardware_info.hardware_parameters.erase("right_pwm_pin");
    EXPECT_EQ(hw->on_init(params), hardware_interface::CallbackReturn::ERROR);
  }

  // Duplicate motor drive pin collision
  {
    auto hw = loader.createUniqueInstance(kPluginLookupName);
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = make_valid_in1_in2_info();
    params.hardware_info.hardware_parameters["right_pwm_pin"] = "12";
    EXPECT_EQ(hw->on_init(params), hardware_interface::CallbackReturn::ERROR);
  }

  // Invalid max_wheel_rad_s
  {
    auto hw = loader.createUniqueInstance(kPluginLookupName);
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = make_valid_in1_in2_info();
    params.hardware_info.hardware_parameters["max_wheel_rad_s"] = "0.0";
    EXPECT_EQ(hw->on_init(params), hardware_interface::CallbackReturn::ERROR);
  }
}

TEST(RpiDiffDriveHardwareTest, LifecycleAndOpenLoopIntegration)
{
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
    "hardware_interface", "hardware_interface::SystemInterface");
  auto hw = loader.createUniqueInstance(kPluginLookupName);
  ASSERT_NE(hw, nullptr);

  hardware_interface::HardwareComponentParams comp_params;
  comp_params.hardware_info = make_valid_in1_in2_info();
  comp_params.logger = rclcpp::get_logger("test_rpi_diff_drive");
  comp_params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);

  ASSERT_EQ(hw->init(comp_params), hardware_interface::CallbackReturn::SUCCESS);

  auto state_ifs = hw->on_export_state_interfaces();
  auto cmd_ifs = hw->on_export_command_interfaces();
  ASSERT_EQ(state_ifs.size(), 4u);
  ASSERT_EQ(cmd_ifs.size(), 2u);

  const rclcpp_lifecycle::State unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    hardware_interface::lifecycle_state_names::UNCONFIGURED);
  const rclcpp_lifecycle::State inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
  const rclcpp_lifecycle::State active(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    hardware_interface::lifecycle_state_names::ACTIVE);

  ASSERT_EQ(hw->on_configure(unconfigured), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hw->on_activate(inactive), hardware_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time t0(0, 0, RCL_STEADY_TIME);
  const rclcpp::Duration dt = rclcpp::Duration::from_seconds(0.5);

  // Command wheel velocities within max_wheel_rad_s (10.0)
  hw->set_command("left_wheel_joint/velocity", 4.0);
  hw->set_command("right_wheel_joint/velocity", -6.0);

  ASSERT_EQ(hw->write(t0, dt), hardware_interface::return_type::OK);
  ASSERT_EQ(hw->read(t0, dt), hardware_interface::return_type::OK);

  EXPECT_DOUBLE_EQ(hw->get_state("left_wheel_joint/velocity"), 4.0);
  EXPECT_DOUBLE_EQ(hw->get_state("left_wheel_joint/position"), 2.0);
  EXPECT_DOUBLE_EQ(hw->get_state("right_wheel_joint/velocity"), -6.0);
  EXPECT_DOUBLE_EQ(hw->get_state("right_wheel_joint/position"), -3.0);

  // Commands exceeding max_wheel_rad_s (10.0) should clamp to +/-10.0
  const rclcpp::Duration dt2 = rclcpp::Duration::from_seconds(0.1);
  hw->set_command("left_wheel_joint/velocity", 25.0);
  hw->set_command("right_wheel_joint/velocity", -25.0);

  ASSERT_EQ(hw->write(t0, dt2), hardware_interface::return_type::OK);
  ASSERT_EQ(hw->read(t0, dt2), hardware_interface::return_type::OK);

  EXPECT_DOUBLE_EQ(hw->get_state("left_wheel_joint/velocity"), 10.0);
  EXPECT_DOUBLE_EQ(hw->get_state("left_wheel_joint/position"), 3.0);
  EXPECT_DOUBLE_EQ(hw->get_state("right_wheel_joint/velocity"), -10.0);
  EXPECT_DOUBLE_EQ(hw->get_state("right_wheel_joint/position"), -4.0);

  // Deactivate stops outputs and zeroes velocity state while preserving position
  ASSERT_EQ(hw->on_deactivate(active), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hw->write(t0, dt2), hardware_interface::return_type::OK);
  ASSERT_EQ(hw->read(t0, dt2), hardware_interface::return_type::OK);

  EXPECT_DOUBLE_EQ(hw->get_state("left_wheel_joint/velocity"), 0.0);
  EXPECT_DOUBLE_EQ(hw->get_state("left_wheel_joint/position"), 3.0);
  EXPECT_DOUBLE_EQ(hw->get_state("right_wheel_joint/velocity"), 0.0);
  EXPECT_DOUBLE_EQ(hw->get_state("right_wheel_joint/position"), -4.0);

  ASSERT_EQ(hw->on_cleanup(inactive), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hw->on_shutdown(unconfigured), hardware_interface::CallbackReturn::SUCCESS);
}

TEST(RpiDiffDriveHardwareTest, ResourceManagerUrdfLoadAndCycle)
{
  const std::string urdf = R"(<?xml version="1.0"?>
<robot name="rpi_bot">
  <link name="base_link"/>
  <link name="left_wheel"/>
  <link name="right_wheel"/>
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="left_wheel"/>
  </joint>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="right_wheel"/>
  </joint>
  <ros2_control name="RpiBotSystem" type="system">
    <hardware>
      <plugin>rpi_bot_hardware/RpiDiffDriveHardware</plugin>
      <param name="driver_type">bts7960_dual_pwm</param>
      <param name="pwm_frequency">2000</param>
      <param name="max_wheel_rad_s">12.0</param>
      <param name="left_rpwm_pin">12</param>
      <param name="left_lpwm_pin">13</param>
      <param name="right_rpwm_pin">18</param>
      <param name="right_lpwm_pin">19</param>
      <param name="mock_gpio">true</param>
    </hardware>
    <joint name="left_wheel_joint">
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="right_wheel_joint">
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
</robot>
)";

  hardware_interface::ResourceManagerParams rm_params;
  rm_params.robot_description = urdf;
  rm_params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  rm_params.logger = rclcpp::get_logger("test_resource_manager");
  rm_params.activate_all = false;
  rm_params.update_rate = 50;

  hardware_interface::ResourceManager rm(rm_params, true);
  ASSERT_EQ(rm.system_components_size(), 1u);

  rclcpp_lifecycle::State active_state(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    hardware_interface::lifecycle_state_names::ACTIVE);
  ASSERT_EQ(
    rm.set_component_state("RpiBotSystem", active_state),
    hardware_interface::return_type::OK);

  {
    auto left_cmd = rm.claim_command_interface("left_wheel_joint/velocity");
    auto right_cmd = rm.claim_command_interface("right_wheel_joint/velocity");
    auto left_pos = rm.claim_state_interface("left_wheel_joint/position");
    auto right_pos = rm.claim_state_interface("right_wheel_joint/position");
    auto left_vel = rm.claim_state_interface("left_wheel_joint/velocity");
    auto right_vel = rm.claim_state_interface("right_wheel_joint/velocity");

    ASSERT_TRUE(left_cmd.set_value(3.0));
    ASSERT_TRUE(right_cmd.set_value(-2.0));

    const rclcpp::Time t(0, 0, RCL_STEADY_TIME);
    const rclcpp::Duration dt = rclcpp::Duration::from_seconds(0.25);

    const auto write_status = rm.write(t, dt);
    EXPECT_EQ(write_status.result, hardware_interface::return_type::OK);
    const auto read_status = rm.read(t, dt);
    EXPECT_EQ(read_status.result, hardware_interface::return_type::OK);

    const auto left_pos_opt = left_pos.get_optional();
    const auto right_pos_opt = right_pos.get_optional();
    const auto left_vel_opt = left_vel.get_optional();
    const auto right_vel_opt = right_vel.get_optional();
    ASSERT_TRUE(left_pos_opt.has_value());
    ASSERT_TRUE(right_pos_opt.has_value());
    ASSERT_TRUE(left_vel_opt.has_value());
    ASSERT_TRUE(right_vel_opt.has_value());
    EXPECT_DOUBLE_EQ(left_pos_opt.value(), 0.75);
    EXPECT_DOUBLE_EQ(right_pos_opt.value(), -0.5);
    EXPECT_DOUBLE_EQ(left_vel_opt.value(), 3.0);
    EXPECT_DOUBLE_EQ(right_vel_opt.value(), -2.0);
  }

  rclcpp_lifecycle::State inactive_state(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
  ASSERT_EQ(
    rm.set_component_state("RpiBotSystem", inactive_state),
    hardware_interface::return_type::OK);
}

TEST(RpiDiffDriveHardwareTest, ResourceManagerL298nDualPwmUrdfLoadAndCycle)
{
  const std::string urdf = R"(<?xml version="1.0"?>
<robot name="rpi_bot">
  <link name="base_link"/>
  <link name="left_wheel"/>
  <link name="right_wheel"/>
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="left_wheel"/>
  </joint>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="right_wheel"/>
  </joint>
  <ros2_control name="RpiBotSystem" type="system">
    <hardware>
      <plugin>rpi_bot_hardware/RpiDiffDriveHardware</plugin>
      <param name="driver_type">l298n_dual_pwm</param>
      <param name="pwm_frequency">1000</param>
      <param name="max_wheel_rad_s">15.0</param>
      <param name="left_in1_pin">17</param>
      <param name="left_in2_pin">27</param>
      <param name="right_in1_pin">22</param>
      <param name="right_in2_pin">23</param>
      <param name="mock_gpio">true</param>
    </hardware>
    <joint name="left_wheel_joint">
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="right_wheel_joint">
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
</robot>
)";

  hardware_interface::ResourceManagerParams rm_params;
  rm_params.robot_description = urdf;
  rm_params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  rm_params.logger = rclcpp::get_logger("test_resource_manager_l298n");
  rm_params.activate_all = false;
  rm_params.update_rate = 50;

  hardware_interface::ResourceManager rm(rm_params, true);
  ASSERT_EQ(rm.system_components_size(), 1u);

  rclcpp_lifecycle::State active_state(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    hardware_interface::lifecycle_state_names::ACTIVE);
  ASSERT_EQ(
    rm.set_component_state("RpiBotSystem", active_state),
    hardware_interface::return_type::OK);

  {
    auto left_cmd = rm.claim_command_interface("left_wheel_joint/velocity");
    auto right_cmd = rm.claim_command_interface("right_wheel_joint/velocity");
    auto left_pos = rm.claim_state_interface("left_wheel_joint/position");
    auto right_pos = rm.claim_state_interface("right_wheel_joint/position");
    auto left_vel = rm.claim_state_interface("left_wheel_joint/velocity");
    auto right_vel = rm.claim_state_interface("right_wheel_joint/velocity");

    ASSERT_TRUE(left_cmd.set_value(5.0));
    ASSERT_TRUE(right_cmd.set_value(-4.0));

    const rclcpp::Time t(0, 0, RCL_STEADY_TIME);
    const rclcpp::Duration dt = rclcpp::Duration::from_seconds(0.5);

    EXPECT_EQ(rm.write(t, dt).result, hardware_interface::return_type::OK);
    EXPECT_EQ(rm.read(t, dt).result, hardware_interface::return_type::OK);

    const auto left_pos_opt = left_pos.get_optional();
    const auto right_pos_opt = right_pos.get_optional();
    const auto left_vel_opt = left_vel.get_optional();
    const auto right_vel_opt = right_vel.get_optional();
    ASSERT_TRUE(left_pos_opt.has_value());
    ASSERT_TRUE(right_pos_opt.has_value());
    ASSERT_TRUE(left_vel_opt.has_value());
    ASSERT_TRUE(right_vel_opt.has_value());
    EXPECT_DOUBLE_EQ(left_pos_opt.value(), 2.5);
    EXPECT_DOUBLE_EQ(right_pos_opt.value(), -2.0);
    EXPECT_DOUBLE_EQ(left_vel_opt.value(), 5.0);
    EXPECT_DOUBLE_EQ(right_vel_opt.value(), -4.0);
  }

  rclcpp_lifecycle::State inactive_state(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
  ASSERT_EQ(
    rm.set_component_state("RpiBotSystem", inactive_state),
    hardware_interface::return_type::OK);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
