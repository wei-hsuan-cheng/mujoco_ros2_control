// Copyright (c) 2025 Sangtaek Lee
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "hardware_interface/system_interface.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>
#include <utility>

#include <unistd.h>

#include "mujoco_ros2_control/mujoco_ros2_control.hpp"
#include "mujoco_ros2_control/model_error.hpp"
#include "rcl/arguments.h"
#include "rcl/time.h"

namespace
{
std::string lower_copy(std::string value)
{
  std::transform(
    value.begin(),
    value.end(),
    value.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return value;
}

// The controller manager loads the URDF itself unless the resource manager reports
// its components initialized; here the MuJoCo systems are imported directly instead.
class MujocoResourceManager : public hardware_interface::ResourceManager
{
public:
  using hardware_interface::ResourceManager::ResourceManager;
  void mark_components_initialized() { components_are_loaded_and_initialized_ = true; }
};
}  // namespace

namespace mujoco_ros2_control
{
MujocoRos2Control::MujocoRos2Control(
  rclcpp::Node::SharedPtr &node, mjModel *mujoco_model, mjData *mujoco_data)
    : node_(node),
      mj_model_(mujoco_model),
      mj_data_(mujoco_data),
      logger_(rclcpp::get_logger(node_->get_name() + std::string(".mujoco_ros2_control"))),
      control_period_(rclcpp::Duration(1, 0)),
      last_update_sim_time_ros_(0, 0, RCL_ROS_TIME)
{
}

MujocoRos2Control::~MujocoRos2Control()
{
  stop_cm_thread_ = true;
  for (const auto &path : controller_param_file_copies_) std::remove(path.c_str());
  // remove_node throws if the node is no longer associated with the executor, and a
  // destructor that throws while another exception is unwinding terminates the
  // process (std::terminate) instead of shutting down.
  try
  {
    if (cm_executor_ && controller_manager_)
    {
      cm_executor_->remove_node(controller_manager_);
    }
  }
  catch (const std::exception &e)
  {
    RCLCPP_WARN_STREAM(logger_, "Could not remove the controller manager node: " << e.what());
  }
  if (cm_executor_) cm_executor_->cancel();

  if (cm_thread_.joinable()) cm_thread_.join();
}

std::string MujocoRos2Control::get_robot_description()
{
  // Getting robot description from parameter first. If not set trying from topic
  std::string robot_description;

  auto node = std::make_shared<rclcpp::Node>(
    "robot_description_node",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  if (node->has_parameter("robot_description"))
  {
    robot_description = node->get_parameter("robot_description").as_string();
    return robot_description;
  }

  RCLCPP_WARN(
    logger_,
    "Failed to get robot_description from parameter. Will listen on the ~/robot_description "
    "topic...");

  auto robot_description_sub = node->create_subscription<std_msgs::msg::String>(
    "robot_description", rclcpp::QoS(1).transient_local(),
    [&](const std_msgs::msg::String::SharedPtr msg)
    {
      if (!msg->data.empty() && robot_description.empty()) robot_description = msg->data;
    });

  while (robot_description.empty() && rclcpp::ok())
  {
    rclcpp::spin_some(node);
    RCLCPP_INFO(node->get_logger(), "Waiting for robot description message");
    rclcpp::sleep_for(std::chrono::milliseconds(500));
  }

  return robot_description;
}

void MujocoRos2Control::init()
{
  clock_publisher_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(
    "/clock", rclcpp::QoS(10).best_effort());
  init_publish_rate();
  init_external_wrench();

  std::string urdf_string = this->get_robot_description();

  // setup actuators and mechanism control node.
  std::vector<hardware_interface::HardwareInfo> control_hardware_info;
  try
  {
    control_hardware_info = hardware_interface::parse_control_resources_from_urdf(urdf_string);
  }
  catch (const std::runtime_error &ex)
  {
    RCLCPP_ERROR_STREAM(logger_, "Error parsing URDF : " << ex.what());
    return;
  }

  try
  {
    robot_hw_sim_loader_.reset(new pluginlib::ClassLoader<MujocoSystemInterface>(
      "mujoco_ros2_control", "mujoco_ros2_control::MujocoSystemInterface"));
  }
  catch (pluginlib::LibraryLoadException &ex)
  {
    RCLCPP_ERROR_STREAM(logger_, "Failed to create hardware interface loader:  " << ex.what());
    return;
  }

  auto resource_manager = std::make_unique<MujocoResourceManager>(
    node_->get_node_clock_interface(), node_->get_node_logging_interface());

  for (const auto &hardware : control_hardware_info)
  {
    std::string robot_hw_sim_type_str_ = hardware.hardware_plugin_name;
    std::unique_ptr<MujocoSystemInterface> mujoco_system;
    try
    {
      mujoco_system = std::unique_ptr<MujocoSystemInterface>(
        robot_hw_sim_loader_->createUnmanagedInstance(robot_hw_sim_type_str_));
    }
    catch (pluginlib::PluginlibException &ex)
    {
      RCLCPP_ERROR_STREAM(logger_, "The plugin failed to load. Error: " << ex.what());
      continue;
    }

    urdf::Model urdf_model;
    urdf_model.initString(urdf_string);
    if (!mujoco_system->init_sim(mj_model_, mj_data_, urdf_model, hardware))
    {
      RCLCPP_FATAL(logger_, "Could not initialize robot simulation interface");
      return;
    }
    // Plant-side sensing and actuation delays from the model-error file (model_error.hpp); with onset: request the
    // node sets them when the error is switched on.
    std::string model_error_file;
    int64_t model_error_seed = -1;
    node_->get_parameter_or("model_error_file", model_error_file, std::string());
    node_->get_parameter_or("model_error_seed", model_error_seed, int64_t{-1});
    if (!model_error_file.empty() && !read_onset(model_error_file).on_request)
    {
      const auto delays = read_delays(model_error_file, model_error_seed);
      mujoco_system->set_delays(delays.sensing, delays.actuation);
      if (delays.sensing > 0.0 || delays.actuation > 0.0)
      {
        RCLCPP_WARN(
          logger_, "Plant delays: sensing %.4f s, actuation %.4f s (model error)", delays.sensing, delays.actuation);
      }
    }

    sim_systems_.push_back(mujoco_system.get());  // owned by the resource manager from here on
    hardware_interface::HardwareComponentParams component_params;
    component_params.hardware_info = hardware;
    component_params.logger = logger_;
    component_params.clock = node_->get_clock();
    resource_manager->import_component(std::move(mujoco_system), component_params);

    rclcpp_lifecycle::State state(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      hardware_interface::lifecycle_state_names::ACTIVE);
    resource_manager->set_component_state(hardware.name, state);
  }

  resource_manager->mark_components_initialized();
  // The controller manager takes ownership below; keep a handle to re-activate the components
  MujocoResourceManager * sim_resource_manager = resource_manager.get();

  // Create the controller manager
  RCLCPP_INFO(logger_, "Loading controller_manager");
  cm_executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  if (!node_->has_parameter("controller_time_from_sim"))
    node_->declare_parameter<bool>("controller_time_from_sim", true);
  controller_time_from_sim_ = node_->get_parameter("controller_time_from_sim").as_bool();
  auto cm_options = controller_manager::get_cm_node_options();
  if (controller_time_from_sim_)
  {
    // The controller manager stamps controller updates with its own clock, which follows /clock:
    // that only advances at mujoco_publish_rate (10 ms steps at the default 100 Hz), and
    // asynchronously. Remap /clock to an unused topic and override the ROS time from the simulation
    // loop instead (update()). use_sim_time stays true, so the controllers it loads still get
    // use_sim_time:=true. They also inherit these arguments, so update() overrides their clocks too.
    cm_options.arguments({"--ros-args", "-r", "/clock:=/mujoco_ros2_control/unused_cm_clock"});
  }
  // Controllers get only the controller manager's node arguments, not the process's global ones. As
  // ros2_control_node does with its argv, pass the launch parameter files on, so the controllers
  // see the parameters launch sets for every node (robot_description, which mit_joint_controller
  // reads as a parameter).
  {
    auto arguments = cm_options.arguments();
    if (arguments.empty()) arguments.push_back("--ros-args");
    rcl_arguments_t *global_arguments =
      &node_->get_node_base_interface()->get_context()->get_rcl_context()->global_arguments;
    char **param_files = nullptr;
    const int param_file_count = rcl_arguments_get_param_files_count(global_arguments);
    if (param_file_count > 0 &&
        rcl_arguments_get_param_files(global_arguments, rcl_get_default_allocator(), &param_files) ==
          RCL_RET_OK)
    {
      const auto allocator = rcl_get_default_allocator();
      for (int i = 0; i < param_file_count; ++i)
      {
        std::string path = param_files[i];
        allocator.deallocate(param_files[i], allocator.state);
        // The controller manager drops every argument of its node options that contains "__ns" or
        // "__node" (taken for a namespace or node-name remap) when it builds a controller's arguments.
        // Launch names its parameter files /tmp/launch_params_<random>, which can contain "__ns":
        // pass such a file on as a copy whose name cannot.
        if (path.find("__ns") != std::string::npos || path.find("__node") != std::string::npos)
        {
          char name[] = "/tmp/mujoco_ros2_control_params_XXXXXX";
          const int fd = mkstemp(name);
          if (fd < 0)
          {
            RCLCPP_ERROR(node_->get_logger(), "Could not copy parameter file %s for the controllers", path.c_str());
            continue;
          }
          close(fd);
          std::ifstream src(path, std::ios::binary);
          std::ofstream dst(name, std::ios::binary | std::ios::trunc);
          dst << src.rdbuf();
          controller_param_file_copies_.push_back(name);
          path = name;
        }
        arguments.push_back("--params-file");
        arguments.push_back(path);
      }
      allocator.deallocate(param_files, allocator.state);
    }
    cm_options.arguments(arguments);
  }
  controller_manager_ = std::make_shared<controller_manager::ControllerManager>(
    std::move(resource_manager), cm_executor_, "controller_manager", node_->get_namespace(), cm_options);
  cm_executor_->add_node(controller_manager_);

  // On creation the controller manager applies hardware_components_initial_state (e.g. an arm
  // starting inactive until a hardware activation controller enables it). In simulation nothing
  // activates those components later, so keep every simulated component active, as on Humble.
  for (const auto &hardware : control_hardware_info)
  {
    rclcpp_lifecycle::State active(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      hardware_interface::lifecycle_state_names::ACTIVE);
    sim_resource_manager->set_component_state(hardware.name, active);
  }

  if (!controller_manager_->has_parameter("update_rate"))
  {
    RCLCPP_ERROR_STREAM(logger_, "controller manager doesn't have an update_rate parameter");
    return;
  }

  auto update_rate = controller_manager_->get_parameter("update_rate").as_int();
  control_period_ = rclcpp::Duration(std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / static_cast<double>(update_rate))));

  // Force setting of use_sime_time parameter (enables the ROS-time override on its clock).
  controller_manager_->set_parameter(
    rclcpp::Parameter("use_sim_time", rclcpp::ParameterValue(true)));
  RCLCPP_INFO(logger_, "Controller time: %s.",
              controller_time_from_sim_ ? "MuJoCo time, set every update" : "/clock");

  stop_cm_thread_ = false;
  auto spin = [this]()
  {
    while (rclcpp::ok() && !stop_cm_thread_)
    {
      cm_executor_->spin_once();
      // Controllers only load through this executor. Not done in update(): the controller manager
      // holds this lock during a switch while waiting for update() to run it.
      if (controller_time_from_sim_)
      {
        std::vector<rclcpp::Clock::SharedPtr> clocks;
        for (const auto &controller : controller_manager_->get_loaded_controllers())
        {
          clocks.push_back(controller.c->get_node()->get_clock());
        }
        std::lock_guard<std::mutex> lock(controller_clocks_mutex_);
        controller_clocks_.swap(clocks);
      }
    }
  };
  cm_thread_ = std::thread(spin);

  init_ground_truth();
  init_object_reset();
}

void MujocoRos2Control::update()
{
  // Get the simulation time and period
  auto sim_time = mj_data_->time;
  int sim_time_sec = static_cast<int>(sim_time);
  int sim_time_nanosec = static_cast<int>((sim_time - sim_time_sec) * 1000000000);

  rclcpp::Time sim_time_ros(sim_time_sec, sim_time_nanosec, RCL_ROS_TIME);
  rclcpp::Duration sim_period = sim_time_ros - last_update_sim_time_ros_;
  publish_this_step_ = should_publish(sim_time_ros);

  publish_sim_time(sim_time_ros);
  if (gt_enabled_)
  {
    publish_ground_truth(sim_time_ros);
  }

  // Teleport requested bodies before mj_step1 so kinematics, collisions and constraints are all
  // recomputed from the restored pose. Applying them after mj_step1 would let mj_step2 integrate
  // contact data belonging to the pose the object just left.
  apply_object_resets();

  mj_step1(mj_model_, mj_data_);

  if (sim_period >= control_period_)
  {
    if (controller_time_from_sim_)
    {
      rcl_set_ros_time_override(controller_manager_->get_clock()->get_clock_handle(),
                                sim_time_ros.nanoseconds());
      std::lock_guard<std::mutex> lock(controller_clocks_mutex_);
      for (const auto &clock : controller_clocks_)
      {
        rcl_set_ros_time_override(clock->get_clock_handle(), sim_time_ros.nanoseconds());
      }
    }
    controller_manager_->read(sim_time_ros, sim_period);
    controller_manager_->update(sim_time_ros, sim_period);
    last_update_sim_time_ros_ = sim_time_ros;
  }

  // use same time as for read and update call - this is how it is done in ros2_control_node
  controller_manager_->write(sim_time_ros, sim_period);

  apply_external_wrenches();

  mj_step2(mj_model_, mj_data_);
  for (auto *system : sim_systems_)
  {
    system->post_step();
  }
}

void MujocoRos2Control::update_controller_manager()
{
  // The controller manager refuses a zero time until its clock has started, and with
  // use_sim_time the clock starts only on a non-zero /clock. Physics has not advanced, so
  // hold the time one nanosecond in and publish it.
  const rclcpp::Time sim_time(0, 1, RCL_ROS_TIME);
  rosgraph_msgs::msg::Clock sim_time_msg;
  sim_time_msg.clock = sim_time;
  clock_publisher_->publish(sim_time_msg);
  const rclcpp::Duration zero_period(0, 0);
  controller_manager_->read(sim_time, zero_period);
  controller_manager_->update(sim_time, zero_period);
  controller_manager_->write(sim_time, zero_period);
}

void MujocoRos2Control::set_delays(double sensing, double actuation)
{
  for (auto *system : sim_systems_)
  {
    system->set_delays(sensing, actuation);
  }
}

void MujocoRos2Control::add_viewer_geoms(mjvScene *scene, const ViewerOverlay &overlay)
{
  for (auto *system : sim_systems_)
  {
    system->add_viewer_geoms(scene, overlay);
  }
}

void MujocoRos2Control::init_publish_rate()
{
  if (!node_->has_parameter("mujoco_publish_rate"))
    node_->declare_parameter<double>("mujoco_publish_rate", 100.0);

  mujoco_publish_rate_ = node_->get_parameter("mujoco_publish_rate").as_double();
  if (!std::isfinite(mujoco_publish_rate_))
  {
    RCLCPP_WARN(
      logger_,
      "Invalid mujoco_publish_rate %.3f. Using 100.0 Hz.",
      mujoco_publish_rate_);
    mujoco_publish_rate_ = 100.0;
  }

  if (mujoco_publish_rate_ > 0.0)
  {
    mujoco_publish_period_ = rclcpp::Duration::from_seconds(1.0 / mujoco_publish_rate_);
  }
  else
  {
    mujoco_publish_period_ = rclcpp::Duration(0, 0);
  }

  const std::string rate_text =
    mujoco_publish_rate_ > 0.0 ? std::to_string(mujoco_publish_rate_) + " Hz" : "unlimited";
  RCLCPP_INFO(logger_, "MuJoCo publish rate limit: %s.", rate_text.c_str());
}

bool MujocoRos2Control::should_publish(const rclcpp::Time &stamp)
{
  if (mujoco_publish_period_ <= rclcpp::Duration(0, 0))
  {
    return true;
  }
  if ((stamp - last_mujoco_publish_time_) < mujoco_publish_period_)
  {
    return false;
  }
  last_mujoco_publish_time_ = stamp;
  return true;
}

void MujocoRos2Control::publish_sim_time(rclcpp::Time sim_time)
{
  if (!publish_this_step_) return;

  // TODO(sangteak601)
  rosgraph_msgs::msg::Clock sim_time_msg;
  sim_time_msg.clock = sim_time;
  clock_publisher_->publish(sim_time_msg);
}

void MujocoRos2Control::init_external_wrench()
{
  if (!node_->has_parameter("mujoco_external_wrench_enabled"))
    node_->declare_parameter<bool>("mujoco_external_wrench_enabled", true);
  if (!node_->has_parameter("mujoco_external_wrench_timeout"))
    node_->declare_parameter<double>("mujoco_external_wrench_timeout", 0.1);
  if (!node_->has_parameter("mujoco_external_wrench_topic"))
    node_->declare_parameter<std::string>("mujoco_external_wrench_topic", "~/external_wrench");
  if (!node_->has_parameter("mujoco_legacy_external_wrench_topic"))
    node_->declare_parameter<std::string>(
      "mujoco_legacy_external_wrench_topic",
      "~/external_wrench_stamped");
  if (!node_->has_parameter("mujoco_legacy_external_wrench_frame"))
    node_->declare_parameter<std::string>("mujoco_legacy_external_wrench_frame", "world");
  if (!node_->has_parameter("mujoco_external_wrench_visualization_topic"))
    node_->declare_parameter<std::string>(
      "mujoco_external_wrench_visualization_topic",
      "~/external_wrench_visualization");

  external_wrench_enabled_ =
    node_->get_parameter("mujoco_external_wrench_enabled").as_bool();
  external_wrench_timeout_ =
    node_->get_parameter("mujoco_external_wrench_timeout").as_double();
  const auto external_wrench_topic =
    node_->get_parameter("mujoco_external_wrench_topic").as_string();
  const auto legacy_external_wrench_topic =
    node_->get_parameter("mujoco_legacy_external_wrench_topic").as_string();
  legacy_external_wrench_frame_ = normalize_external_wrench_frame(
    node_->get_parameter("mujoco_legacy_external_wrench_frame").as_string(),
    "");
  const auto external_wrench_visualization_topic =
    node_->get_parameter("mujoco_external_wrench_visualization_topic").as_string();

  if (!std::isfinite(external_wrench_timeout_) || external_wrench_timeout_ < 0.0)
  {
    RCLCPP_WARN(
      logger_,
      "Invalid mujoco_external_wrench_timeout %.3f. Using 0.1 seconds.",
      external_wrench_timeout_);
    external_wrench_timeout_ = 0.1;
  }

  if (!external_wrench_enabled_)
  {
    RCLCPP_INFO(logger_, "MuJoCo external wrench topic is disabled.");
    return;
  }

  external_wrench_sub_ =
    node_->create_subscription<mujoco_ros2_control::msg::MujocoExternalWrench>(
    external_wrench_topic,
    rclcpp::QoS(10).best_effort(),
    std::bind(&MujocoRos2Control::external_wrench_callback, this, std::placeholders::_1));
  legacy_external_wrench_sub_ = node_->create_subscription<geometry_msgs::msg::WrenchStamped>(
    legacy_external_wrench_topic,
    rclcpp::QoS(10).best_effort(),
    std::bind(
      &MujocoRos2Control::legacy_external_wrench_callback,
      this,
      std::placeholders::_1));
  external_wrench_visualization_pub_ =
    node_->create_publisher<geometry_msgs::msg::WrenchStamped>(
      external_wrench_visualization_topic,
      rclcpp::QoS(10).best_effort());

  RCLCPP_INFO(
    logger_,
    "MuJoCo external wrench topic enabled on %s with %.3f s timeout. "
    "Legacy WrenchStamped topic: %s, legacy wrench frame: %s, visualization topic: %s.",
    external_wrench_topic.c_str(),
    external_wrench_timeout_,
    legacy_external_wrench_topic.c_str(),
    legacy_external_wrench_frame_.c_str(),
    external_wrench_visualization_topic.c_str());
}

void MujocoRos2Control::external_wrench_callback(
  const mujoco_ros2_control::msg::MujocoExternalWrench::SharedPtr msg)
{
  if (!external_wrench_enabled_) return;

  if (msg->body_name.empty())
  {
    RCLCPP_WARN_THROTTLE(
      logger_,
      *node_->get_clock(),
      2000,
      "Ignoring external wrench command with empty body_name.");
    return;
  }

  const std::string requested_frame =
    msg->wrench_frame.empty() ? msg->header.frame_id : msg->wrench_frame;
  queue_external_wrench_command(msg->body_name, requested_frame, msg->wrench);
}

void MujocoRos2Control::legacy_external_wrench_callback(
  const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
{
  if (!external_wrench_enabled_) return;

  if (msg->header.frame_id.empty())
  {
    RCLCPP_WARN_THROTTLE(
      logger_,
      *node_->get_clock(),
      2000,
      "Ignoring legacy external wrench command with empty header.frame_id. "
      "Set frame_id to a MuJoCo body name.");
    return;
  }

  queue_external_wrench_command(
    msg->header.frame_id,
    legacy_external_wrench_frame_,
    msg->wrench);
}

void MujocoRos2Control::queue_external_wrench_command(
  const std::string &body_name,
  const std::string &wrench_frame,
  const geometry_msgs::msg::Wrench &wrench)
{
  PendingExternalWrench command;
  command.body_name = body_name;
  command.wrench_frame = normalize_external_wrench_frame(wrench_frame, body_name);
  command.wrench = {
    static_cast<mjtNum>(wrench.force.x),
    static_cast<mjtNum>(wrench.force.y),
    static_cast<mjtNum>(wrench.force.z),
    static_cast<mjtNum>(wrench.torque.x),
    static_cast<mjtNum>(wrench.torque.y),
    static_cast<mjtNum>(wrench.torque.z)};

  for (const auto value : command.wrench)
  {
    if (!std::isfinite(static_cast<double>(value)))
    {
      RCLCPP_WARN_THROTTLE(
        logger_,
        *node_->get_clock(),
        2000,
        "Ignoring external wrench command for body '%s' because it contains "
        "non-finite values.",
        command.body_name.c_str());
      return;
    }
  }

  {
    std::lock_guard<std::mutex> lock(external_wrench_mutex_);
    pending_external_wrenches_.push_back(std::move(command));
  }
}

std::string MujocoRos2Control::normalize_external_wrench_frame(
  const std::string &wrench_frame,
  const std::string &body_name) const
{
  const std::string frame = lower_copy(wrench_frame);
  if (frame.empty() || frame == "body" || frame == "local")
  {
    return body_name;
  }
  if (frame == "world" || frame == "global")
  {
    return "world";
  }
  return wrench_frame;
}

bool MujocoRos2Control::transform_external_wrench_to_world(
  const ActiveExternalWrench &command,
  int target_body_id,
  std::array<mjtNum, 6> &world_wrench) const
{
  if (lower_copy(command.wrench_frame) == "world")
  {
    world_wrench = command.wrench;
    return true;
  }

  int frame_body_id = mj_name2id(mj_model_, mjOBJ_BODY, command.wrench_frame.c_str());
  if (frame_body_id <= 0)
  {
    frame_body_id = target_body_id;
    RCLCPP_WARN_THROTTLE(
      logger_,
      *node_->get_clock(),
      2000,
      "External wrench frame '%s' is not a MuJoCo body or world frame. "
      "Using target body '%s' as the wrench frame.",
      command.wrench_frame.c_str(),
      command.body_name.c_str());
  }

  const mjtNum *xmat = mj_data_->xmat + 9 * frame_body_id;
  for (int row = 0; row < 3; ++row)
  {
    world_wrench[static_cast<size_t>(row)] =
      xmat[3 * row + 0] * command.wrench[0] +
      xmat[3 * row + 1] * command.wrench[1] +
      xmat[3 * row + 2] * command.wrench[2];
    world_wrench[static_cast<size_t>(3 + row)] =
      xmat[3 * row + 0] * command.wrench[3] +
      xmat[3 * row + 1] * command.wrench[4] +
      xmat[3 * row + 2] * command.wrench[5];
  }

  return true;
}

void MujocoRos2Control::transform_world_wrench_to_body(
  int body_id,
  const std::array<mjtNum, 6> &world_wrench,
  std::array<mjtNum, 6> &body_wrench) const
{
  const mjtNum *xmat = mj_data_->xmat + 9 * body_id;
  for (int col = 0; col < 3; ++col)
  {
    body_wrench[static_cast<size_t>(col)] =
      xmat[col] * world_wrench[0] +
      xmat[3 + col] * world_wrench[1] +
      xmat[6 + col] * world_wrench[2];
    body_wrench[static_cast<size_t>(3 + col)] =
      xmat[col] * world_wrench[3] +
      xmat[3 + col] * world_wrench[4] +
      xmat[6 + col] * world_wrench[5];
  }
}

void MujocoRos2Control::publish_external_wrench_visualization(
  const std::string &body_name,
  const std::array<mjtNum, 6> &body_wrench)
{
  if (!external_wrench_visualization_pub_) return;

  geometry_msgs::msg::WrenchStamped visualization_msg;
  const auto stamp = node_->get_clock()->now();
  visualization_msg.header.stamp.sec = static_cast<int32_t>(stamp.seconds());
  visualization_msg.header.stamp.nanosec =
    static_cast<uint32_t>(stamp.nanoseconds() % 1000000000);
  visualization_msg.header.frame_id = body_name;
  visualization_msg.wrench.force.x = static_cast<double>(body_wrench[0]);
  visualization_msg.wrench.force.y = static_cast<double>(body_wrench[1]);
  visualization_msg.wrench.force.z = static_cast<double>(body_wrench[2]);
  visualization_msg.wrench.torque.x = static_cast<double>(body_wrench[3]);
  visualization_msg.wrench.torque.y = static_cast<double>(body_wrench[4]);
  visualization_msg.wrench.torque.z = static_cast<double>(body_wrench[5]);
  external_wrench_visualization_pub_->publish(visualization_msg);
}

void MujocoRos2Control::apply_external_wrenches()
{
  if (!external_wrench_enabled_) return;

  mju_zero(mj_data_->xfrc_applied, 6 * mj_model_->nbody);

  std::vector<PendingExternalWrench> pending_commands;
  {
    std::lock_guard<std::mutex> lock(external_wrench_mutex_);
    pending_commands.swap(pending_external_wrenches_);
  }

  for (const auto &command : pending_commands)
  {
    const int body_id = mj_name2id(mj_model_, mjOBJ_BODY, command.body_name.c_str());
    if (body_id <= 0)
    {
      RCLCPP_WARN_THROTTLE(
        logger_,
        *node_->get_clock(),
        2000,
        "Ignoring external wrench command for unknown or unsupported MuJoCo "
        "body '%s'. header.frame_id must be a non-world body name.",
        command.body_name.c_str());
      continue;
    }

    ActiveExternalWrench active_command;
    active_command.body_name = command.body_name;
    active_command.wrench_frame = command.wrench_frame;
    active_command.wrench = command.wrench;
    active_command.end_time = mj_data_->time + external_wrench_timeout_;
    active_external_wrenches_[body_id] = active_command;
  }

  for (auto it = active_external_wrenches_.begin(); it != active_external_wrenches_.end();)
  {
    if (mj_data_->time > it->second.end_time)
    {
      publish_external_wrench_visualization(it->second.body_name, std::array<mjtNum, 6>{});
      it = active_external_wrenches_.erase(it);
      continue;
    }

    std::array<mjtNum, 6> world_wrench{};
    if (!transform_external_wrench_to_world(it->second, it->first, world_wrench))
    {
      ++it;
      continue;
    }

    for (int i = 0; i < 6; ++i)
    {
      mj_data_->xfrc_applied[6 * it->first + i] = world_wrench[static_cast<size_t>(i)];
    }

    std::array<mjtNum, 6> body_wrench{};
    transform_world_wrench_to_body(it->first, world_wrench, body_wrench);
    if (publish_this_step_)
    {
      publish_external_wrench_visualization(it->second.body_name, body_wrench);
    }
    ++it;
  }
}

void MujocoRos2Control::init_object_reset()
{
  reset_objects_srv_ = node_->create_service<diagnostic_msgs::srv::AddDiagnostics>(
    "~/reset_objects",
    std::bind(
      &MujocoRos2Control::object_reset_callback, this, std::placeholders::_1,
      std::placeholders::_2));

  RCLCPP_INFO_STREAM(
    logger_,
    "Object reset service ready on ~/reset_objects; pass free body names in load_namespace as a "
    "comma-separated list, e.g. \"box_1,box_2\".");
}

// Names are validated here, on the service thread, so a caller learns immediately that a body is
// unknown or not free-floating. Only body ids reach the physics thread.
void MujocoRos2Control::object_reset_callback(
  const std::shared_ptr<diagnostic_msgs::srv::AddDiagnostics::Request> request,
  std::shared_ptr<diagnostic_msgs::srv::AddDiagnostics::Response> response)
{
  std::vector<int> body_ids;
  std::vector<std::string> accepted;
  std::vector<std::string> rejected;

  std::stringstream names(request->load_namespace);
  std::string name;
  while (std::getline(names, name, ','))
  {
    const auto first = name.find_first_not_of(" \t\n\r");
    if (first == std::string::npos) continue;
    const auto last = name.find_last_not_of(" \t\n\r");
    name = name.substr(first, last - first + 1);

    const int body_id = mj_name2id(mj_model_, mjOBJ_BODY, name.c_str());
    if (body_id < 0)
    {
      rejected.push_back(name + " (no such body)");
      continue;
    }

    // Restoring qpos only makes sense for a body that owns a free joint. Refusing anything else
    // keeps a mistyped name from teleporting part of the robot.
    const int joint_id = mj_model_->body_jntadr[body_id];
    if (
      mj_model_->body_jntnum[body_id] != 1 || joint_id < 0 ||
      mj_model_->jnt_type[joint_id] != mjJNT_FREE)
    {
      rejected.push_back(name + " (not a free body)");
      continue;
    }

    body_ids.push_back(body_id);
    accepted.push_back(name);
  }

  if (accepted.empty() && rejected.empty())
  {
    response->success = false;
    response->message = "No body names given; set load_namespace to e.g. \"box_1,box_2\".";
    return;
  }

  if (!body_ids.empty())
  {
    std::lock_guard<std::mutex> lock(object_reset_mutex_);
    pending_object_resets_.insert(pending_object_resets_.end(), body_ids.begin(), body_ids.end());
  }

  std::stringstream message;
  message << "queued for reset: ";
  for (size_t i = 0; i < accepted.size(); ++i)
  {
    message << (i ? ", " : "") << accepted[i];
  }
  if (accepted.empty()) message << "(none)";
  if (!rejected.empty())
  {
    message << "; rejected: ";
    for (size_t i = 0; i < rejected.size(); ++i)
    {
      message << (i ? ", " : "") << rejected[i];
    }
  }

  response->success = rejected.empty();
  response->message = message.str();
}

// Runs on the physics thread. qpos0 holds the configuration the model was compiled with, so it is
// the pose each body had on the first launch - no snapshot needed.
void MujocoRos2Control::apply_object_resets()
{
  std::vector<int> body_ids;
  {
    std::lock_guard<std::mutex> lock(object_reset_mutex_);
    if (pending_object_resets_.empty()) return;
    body_ids.swap(pending_object_resets_);
  }

  for (const int body_id : body_ids)
  {
    const int joint_id = mj_model_->body_jntadr[body_id];
    const int qpos_adr = mj_model_->jnt_qposadr[joint_id];
    const int dof_adr = mj_model_->jnt_dofadr[joint_id];

    // A free joint spans 7 qpos (position then wxyz quaternion) and 6 qvel.
    std::copy_n(mj_model_->qpos0 + qpos_adr, 7, mj_data_->qpos + qpos_adr);
    std::fill_n(mj_data_->qvel + dof_adr, 6, static_cast<mjtNum>(0));
    std::fill_n(mj_data_->qacc + dof_adr, 6, static_cast<mjtNum>(0));
    std::fill_n(mj_data_->xfrc_applied + 6 * body_id, 6, static_cast<mjtNum>(0));

    RCLCPP_INFO_STREAM(
      logger_,
      "Reset body '" << mj_id2name(mj_model_, mjOBJ_BODY, body_id) << "' to its initial pose.");
  }
}

void MujocoRos2Control::init_ground_truth()
{
  if (!node_->has_parameter("gt_enabled"))
    node_->declare_parameter<bool>("gt_enabled", false);
  gt_enabled_ = node_->get_parameter("gt_enabled").as_bool();
  if (!gt_enabled_) return;

  if (!node_->has_parameter("gt_publish_tf"))
    node_->declare_parameter<bool>("gt_publish_tf", false);
  if (!node_->has_parameter("gt_pub_hz"))
    node_->declare_parameter<double>("gt_pub_hz", 120.0);
  if (!node_->has_parameter("gt_odom_topic"))
    node_->declare_parameter<std::string>("gt_odom_topic", "/mujoco/ground_truth/odom");
  if (!node_->has_parameter("gt_root_frame"))
    node_->declare_parameter<std::string>("gt_root_frame", "world");
  if (!node_->has_parameter("gt_frame_prefix"))
    node_->declare_parameter<std::string>("gt_frame_prefix", "");
  if (!node_->has_parameter("gt_frame_suffix"))
    node_->declare_parameter<std::string>("gt_frame_suffix", "");
  if (!node_->has_parameter("gt_body_frames"))
    node_->declare_parameter<std::vector<std::string>>("gt_body_frames", std::vector<std::string>{});

  gt_publish_tf_   = node_->get_parameter("gt_publish_tf").as_bool();
  gt_pub_hz_       = node_->get_parameter("gt_pub_hz").as_double();
  gt_odom_topic_   = node_->get_parameter("gt_odom_topic").as_string();
  gt_root_frame_   = node_->get_parameter("gt_root_frame").as_string();
  gt_frame_prefix_ = node_->get_parameter("gt_frame_prefix").as_string();
  gt_frame_suffix_ = node_->get_parameter("gt_frame_suffix").as_string();

  auto requested_body_frames = node_->get_parameter("gt_body_frames").as_string_array();

  // ---------------- PROTECT: if not specified, fallback ----------------
  if (requested_body_frames.empty())
  {
    RCLCPP_WARN_STREAM(
      logger_,
      "Ground truth enabled but parameter 'gt_body_frames' is empty. "
      "Disabling ground truth publishing. "
      "Set 'gt_body_frames' to enable GT TF/Odom.");

    gt_enabled_ = false;            // 讓 update() 裡面不會再進 publish_ground_truth()
    gt_publish_tf_ = false;

    gt_tf_broadcaster_.reset();
    gt_odom_pub_.reset();

    gt_body_frames_.clear();
    gt_body_ids_.clear();
    gt_odom_child_frame_.clear();
    gt_odom_body_id_ = -1;

    return;
  }

  // Period
  if (gt_pub_hz_ > 0.0 && std::isfinite(gt_pub_hz_))
    gt_period_ = rclcpp::Duration::from_seconds(1.0 / gt_pub_hz_);
  else
    gt_period_ = rclcpp::Duration(0, 0);

  // TF broadcaster / odom pub
  if (gt_publish_tf_)
    gt_tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);

  if (!gt_odom_topic_.empty())
    gt_odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
      gt_odom_topic_, rclcpp::QoS(10).best_effort());

  // Resolve body IDs
  gt_body_ids_.clear();
  gt_body_frames_.clear();
  gt_body_ids_.reserve(requested_body_frames.size());
  gt_body_frames_.reserve(requested_body_frames.size());

  for (const auto &frame_name : requested_body_frames)
  {
    const int body_id = mj_name2id(mj_model_, mjOBJ_BODY, frame_name.c_str());
    if (body_id < 0)
    {
      RCLCPP_WARN_STREAM(
        logger_, "Ground truth: body '" << frame_name << "' not found in MuJoCo model; skipping.");
      continue;
    }
    gt_body_frames_.push_back(frame_name);
    gt_body_ids_.push_back(body_id);
  }

  // ------------- PROTECT: if still none valid, disable GT safely -------------
  if (gt_body_frames_.empty())
  {
    RCLCPP_WARN_STREAM(
      logger_,
      "Ground truth enabled but none of the requested bodies exist in the MuJoCo model. "
      "Disabling ground truth publishing.");
    gt_enabled_ = false;
    gt_tf_broadcaster_.reset();
    gt_odom_pub_.reset();
    return;
  }

  // Choose odom body: prefer mobile_base_link, else first valid
  gt_odom_child_frame_.clear();
  gt_odom_body_id_ = -1;

  for (size_t i = 0; i < gt_body_frames_.size(); ++i)
  {
    if (gt_body_frames_[i] == "mobile_base_link")
    {
      gt_odom_child_frame_ = gt_body_frames_[i];
      gt_odom_body_id_ = gt_body_ids_[i];
      break;
    }
  }
  if (gt_odom_body_id_ < 0)
  {
    gt_odom_child_frame_ = gt_body_frames_.front();
    gt_odom_body_id_ = gt_body_ids_.front();
    RCLCPP_WARN_STREAM(
      logger_,
      "Ground truth: 'mobile_base_link' not in gt_body_frames, using first valid body '"
        << gt_odom_child_frame_ << "' for odom.");
  }

  RCLCPP_INFO_STREAM(
    logger_,
    "Ground truth enabled (publish_tf=" << (gt_publish_tf_ ? "true" : "false")
    << ", hz=" << gt_pub_hz_
    << ", parent_frame=" << gt_root_frame_
    << ", odom_topic=" << gt_odom_topic_
    << ", odom_child_frame=" << gt_odom_child_frame_
    << ", prefix=" << gt_frame_prefix_
    << ", suffix=" << gt_frame_suffix_
    << ", bodies=" << gt_body_frames_.size() << ")");
}

void MujocoRos2Control::publish_ground_truth(const rclcpp::Time &stamp)
{
  if (!gt_enabled_)
  {
    return;
  }
  if (!publish_this_step_)
  {
    return;
  }

  if (gt_period_ > rclcpp::Duration(0, 0) && (stamp - last_gt_pub_time_) < gt_period_)
  {
    return;
  }
  last_gt_pub_time_ = stamp;

  if (gt_publish_tf_ && gt_tf_broadcaster_)
  {
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    transforms.reserve(gt_body_ids_.size());

    for (size_t i = 0; i < gt_body_ids_.size(); ++i)
    {
      const int body_id = gt_body_ids_[i];
      const auto &body_name = gt_body_frames_[i];
      const std::string child_frame = gt_frame_prefix_ + body_name + gt_frame_suffix_;

      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = stamp;
      tf_msg.header.frame_id = gt_root_frame_;
      tf_msg.child_frame_id = child_frame;

      tf_msg.transform.translation.x = mj_data_->xpos[3 * body_id + 0];
      tf_msg.transform.translation.y = mj_data_->xpos[3 * body_id + 1];
      tf_msg.transform.translation.z = mj_data_->xpos[3 * body_id + 2];

      // MuJoCo uses [w, x, y, z]; ROS uses [x, y, z, w]
      tf_msg.transform.rotation.w = mj_data_->xquat[4 * body_id + 0];
      tf_msg.transform.rotation.x = mj_data_->xquat[4 * body_id + 1];
      tf_msg.transform.rotation.y = mj_data_->xquat[4 * body_id + 2];
      tf_msg.transform.rotation.z = mj_data_->xquat[4 * body_id + 3];

      transforms.push_back(std::move(tf_msg));
    }

    gt_tf_broadcaster_->sendTransform(transforms);
  }

  if (gt_odom_pub_ && gt_odom_body_id_ >= 0 && !gt_odom_child_frame_.empty())
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = gt_root_frame_;
    odom.child_frame_id = gt_frame_prefix_ + gt_odom_child_frame_ + gt_frame_suffix_;

    const int body_id = gt_odom_body_id_;

    odom.pose.pose.position.x = mj_data_->xpos[3 * body_id + 0];
    odom.pose.pose.position.y = mj_data_->xpos[3 * body_id + 1];
    odom.pose.pose.position.z = mj_data_->xpos[3 * body_id + 2];

    odom.pose.pose.orientation.w = mj_data_->xquat[4 * body_id + 0];
    odom.pose.pose.orientation.x = mj_data_->xquat[4 * body_id + 1];
    odom.pose.pose.orientation.y = mj_data_->xquat[4 * body_id + 2];
    odom.pose.pose.orientation.z = mj_data_->xquat[4 * body_id + 3];

    mjtNum vel6[6] = {0};
    // XBODY returns (angular, linear) at the link origin in the child frame,
    // matching xpos/xquat above; BODY would use the COM and principal-inertia axes.
    mj_objectVelocity(mj_model_, mj_data_, mjOBJ_XBODY, body_id, vel6, /*flg_local=*/1);

    odom.twist.twist.angular.x = vel6[0];
    odom.twist.twist.angular.y = vel6[1];
    odom.twist.twist.angular.z = vel6[2];
    odom.twist.twist.linear.x = vel6[3];
    odom.twist.twist.linear.y = vel6[4];
    odom.twist.twist.linear.z = vel6[5];

    gt_odom_pub_->publish(odom);
  }
}

}  // namespace mujoco_ros2_control
