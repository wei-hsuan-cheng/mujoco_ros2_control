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

#include "mujoco_ros2_control/mujoco_system.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <limits>
#include <memory>
#include <sstream>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace mujoco_ros2_control
{
namespace
{
constexpr char PARAM_MUJOCO_FORCE_SENSOR_NAME[] = "mujoco_force_sensor_name";
constexpr char PARAM_MUJOCO_TORQUE_SENSOR_NAME[] = "mujoco_torque_sensor_name";
constexpr char PARAM_MUJOCO_QUAT_SENSOR_NAME[] = "mujoco_quat_sensor_name";
constexpr char PARAM_MUJOCO_GYRO_SENSOR_NAME[] = "mujoco_gyro_sensor_name";
constexpr char PARAM_MUJOCO_ACCEL_SENSOR_NAME[] = "mujoco_accel_sensor_name";
constexpr char PARAM_MUJOCO_BODY_NAME[] = "mujoco_body_name";
constexpr char PARAM_MUJOCO_SITE_NAME[] = "mujoco_site_name";
constexpr char PARAM_MUJOCO_CONTACT_BODY_NAME[] = "mujoco_contact_body_name";
constexpr char PARAM_MUJOCO_CONTACT_INCLUDE_SUBTREE[] = "mujoco_contact_include_subtree";
constexpr char PARAM_MUJOCO_CONTACT_FRAME[] = "mujoco_contact_frame";
constexpr char PARAM_MUJOCO_CONTACT_THRESHOLD[] = "mujoco_contact_threshold";
constexpr char PARAM_LIDAR_SCAN_PATTERN[] = "scan_pattern";
constexpr char PARAM_LIDAR_SCAN_PATTERN_FILE[] = "scan_pattern_file";

std::string strip_suffix_after_last_underscore(const std::string &name)
{
  const auto last_underscore = name.rfind('_');
  if (last_underscore == std::string::npos)
  {
    return name;
  }
  return name.substr(0, last_underscore);
}

bool has_sensor_param(
  const hardware_interface::ComponentInfo &sensor, const std::string &param_name)
{
  return sensor.parameters.find(param_name) != sensor.parameters.end();
}

// Numbers separated by spaces or commas, optionally in brackets: "1 2 3", "[1, 2, 3]".
bool parse_numbers(std::string text, std::vector<double> &out)
{
  for (auto &c : text)
  {
    if (c == ',' || c == '[' || c == ']')
    {
      c = ' ';
    }
  }
  std::istringstream stream(text);
  out.clear();
  double value = 0.0;
  while (stream >> value)
  {
    out.push_back(value);
  }
  return stream.eof();
}

std::string lower_copy(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
  return value;
}

std::string get_sensor_param_or_default(
  const hardware_interface::ComponentInfo &sensor, const std::string &param_name,
  const std::string &default_value)
{
  const auto it = sensor.parameters.find(param_name);
  return it != sensor.parameters.end() ? it->second : default_value;
}
}  // namespace

MujocoSystem::MujocoSystem() : logger_(rclcpp::get_logger("")) {}

std::vector<hardware_interface::StateInterface> MujocoSystem::export_state_interfaces()
{
  return std::move(state_interfaces_);
}

std::vector<hardware_interface::CommandInterface> MujocoSystem::export_command_interfaces()
{
  return std::move(command_interfaces_);
}

namespace
{
// Appends the current snapshot and returns the newest one at least `delay` old (the oldest until the buffer is that
// long); older ones are dropped.
const std::vector<double> &delayed(
  std::deque<std::pair<double, std::vector<double>>> &snapshots, double time, double delay, std::vector<double> value)
{
  snapshots.emplace_back(time, std::move(value));
  while (snapshots.size() > 1 && snapshots[1].first <= time - delay)
  {
    snapshots.pop_front();
  }
  return snapshots.front().second;
}
}  // namespace

hardware_interface::return_type MujocoSystem::read(
  const rclcpp::Time & /* time */, const rclcpp::Duration & /* period */)
{
  // read() runs once per controller tick, write() once per physics step: the writes since the
  // previous read are the physics steps of one controller period.
  if (steps_since_tick_ > 0)
  {
    steps_per_tick_ = steps_since_tick_;
  }
  steps_since_tick_ = 0;
  new_tick_ = true;

  // Joint states
  for (auto &joint_state : joint_states_)
  {
    joint_state.position = mj_data_->qpos[joint_state.mj_pos_adr];
    joint_state.velocity = mj_data_->qvel[joint_state.mj_vel_adr];
    // Report the total generalized effort applied at this DOF. For actuator-backed
    // joints this includes MuJoCo motor output; qfrc_applied remains available for
    // direct generalized forces such as external plugins.
    // With several physics steps per controller period, the servo (write()) runs every
    // step, so the last step's force alone aliases (a position PID's derivative kick on
    // each new command, then -kd*qvel on the other steps): report the mean over the
    // steps since the previous read, the effort the plant integrated over the period.
    if (joint_state.effort_steps > 0)
    {
      joint_state.effort = joint_state.effort_sum / joint_state.effort_steps;
    }
    else
    {
      joint_state.effort = mj_data_->qfrc_actuator[joint_state.mj_vel_adr] +
        mj_data_->qfrc_applied[joint_state.mj_vel_adr];
    }
    joint_state.effort_sum = 0.0;
    joint_state.effort_steps = 0;
  }

  // IMU Sensor data
  for (auto &data : imu_sensor_data_)
  {
    data.orientation.data.w() = mj_data_->sensordata[data.orientation.mj_sensor_index];
    data.orientation.data.x() = mj_data_->sensordata[data.orientation.mj_sensor_index + 1];
    data.orientation.data.y() = mj_data_->sensordata[data.orientation.mj_sensor_index + 2];
    data.orientation.data.z() = mj_data_->sensordata[data.orientation.mj_sensor_index + 3];

    data.angular_velocity.data.x() = mj_data_->sensordata[data.angular_velocity.mj_sensor_index];
    data.angular_velocity.data.y() =
      mj_data_->sensordata[data.angular_velocity.mj_sensor_index + 1];
    data.angular_velocity.data.z() =
      mj_data_->sensordata[data.angular_velocity.mj_sensor_index + 2];

    data.linear_acceleration.data.x() =
      mj_data_->sensordata[data.linear_acceleration.mj_sensor_index];
    data.linear_acceleration.data.y() =
      mj_data_->sensordata[data.linear_acceleration.mj_sensor_index + 1];
    data.linear_acceleration.data.z() =
      mj_data_->sensordata[data.linear_acceleration.mj_sensor_index + 2];
  }

  // FT Sensor data
  for (auto &data : ft_sensor_data_)
  {
    data.force.data.x() = -mj_data_->sensordata[data.force.mj_sensor_index];
    data.force.data.y() = -mj_data_->sensordata[data.force.mj_sensor_index + 1];
    data.force.data.z() = -mj_data_->sensordata[data.force.mj_sensor_index + 2];

    data.torque.data.x() = -mj_data_->sensordata[data.torque.mj_sensor_index];
    data.torque.data.y() = -mj_data_->sensordata[data.torque.mj_sensor_index + 1];
    data.torque.data.z() = -mj_data_->sensordata[data.torque.mj_sensor_index + 2];
  }

  update_body_state_data();

  if (sensing_delay_ > 0.0)
  {
    set_sensed_values(delayed(sensing_snapshots_, mj_data_->time, sensing_delay_, sensed_values()));
  }
  else
  {
    sensing_snapshots_.clear();
  }

  // Lidar last: it casts against the current kinematics, which mj_step1 has already
  // computed for this step. Guarded: a sensor fault must not escape read() and
  // tear down the simulation, and an exception thrown here would propagate out of
  // the main loop and abort during unwinding.
  for (auto &lidar : lidars_)
  {
    try
    {
      lidar->update(mj_model_, mj_data_);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR_STREAM_THROTTLE(
        logger_, *rclcpp::Clock::make_shared(), 5000,
        "Lidar '" << lidar->config().name << "' update failed: " << e.what());
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoSystem::write(
  const rclcpp::Time & /* time */, const rclcpp::Duration &period)
{
  // update mimic joint
  for (auto &joint_state : joint_states_)
  {
    if (joint_state.is_mimic)
    {
      joint_state.position_command =
        joint_state.mimic_multiplier *
        joint_states_.at(joint_state.mimicked_joint_index).position_command;
      joint_state.velocity_command =
        joint_state.mimic_multiplier *
        joint_states_.at(joint_state.mimicked_joint_index).velocity_command;
      joint_state.effort_command =
        joint_state.mimic_multiplier *
        joint_states_.at(joint_state.mimicked_joint_index).effort_command;
    }
  }
  // An actuation delay applies the commands of `actuation_delay_` ago; the latest ones are restored afterwards, so the
  // command interfaces keep what the controller wrote.
  std::vector<double> latest_commands;
  if (actuation_delay_ > 0.0)
  {
    latest_commands = command_values();
    set_command_values(delayed(actuation_snapshots_, mj_data_->time, actuation_delay_, latest_commands));
  }
  else
  {
    actuation_snapshots_.clear();
  }
  // Position PID setpoint interpolation (position_command_interpolation): at a tick the latest
  // command becomes the target and the previous target the start of the ramp.
  double alpha = 1.0;
  if (interpolate_position_command_)
  {
    if (new_tick_)
    {
      for (auto &joint_state : joint_states_)
      {
        joint_state.position_command_from = std::isfinite(joint_state.position_command_to)
          ? joint_state.position_command_to : joint_state.position_command;
        joint_state.position_command_to = joint_state.position_command;
      }
      new_tick_ = false;
    }
    alpha = std::min(1.0, (steps_since_tick_ + 1.0) / std::max(1, steps_per_tick_));
  }
  ++steps_since_tick_;

  // Joint states
  for (auto &joint_state : joint_states_)
  {
    if (joint_state.is_effort_pd_enabled)
    {
      // PD + feedforward evaluated against the live state every physics step. The gains may be
      // written by a controller, so a non-finite or negative one is treated as zero.
      const auto gain = [](double g) { return std::isfinite(g) && g > 0.0 ? g : 0.0; };
      double tau =
        gain(joint_state.pd_kp) * (joint_state.position_command - mj_data_->qpos[joint_state.mj_pos_adr]) +
        gain(joint_state.pd_kd) * (joint_state.velocity_command - mj_data_->qvel[joint_state.mj_vel_adr]) +
        joint_state.effort_command;
      if (joint_state.pd_ka > 0.0)
      {
        // The velocity error's rate over this physics step, low-passed; the start-up writes (no step) only take
        // the error, so the first step has no jump.
        const double error = joint_state.velocity_command - mj_data_->qvel[joint_state.mj_vel_adr];
        const double h = mj_model_->opt.timestep;
        if (period.nanoseconds() > 0 && std::isfinite(joint_state.velocity_error_last) && std::isfinite(error))
        {
          const double a = std::exp(-2.0 * M_PI * joint_state.pd_ka_cutoff * h);
          joint_state.velocity_error_rate =
            a * joint_state.velocity_error_rate + (1.0 - a) * (error - joint_state.velocity_error_last) / h;
        }
        joint_state.velocity_error_last = error;
        tau += joint_state.pd_ka * joint_state.velocity_error_rate;
      }
      tau = std::isfinite(tau) ? tau : 0.0;
      if (use_actuator_effort_command_ && joint_state.mj_actuator_id >= 0)
      {
        mj_data_->ctrl[joint_state.mj_actuator_id] = tau;
        mj_data_->qfrc_applied[joint_state.mj_vel_adr] = 0.0;
      }
      else
      {
        mj_data_->qfrc_applied[joint_state.mj_vel_adr] = tau;
      }
      continue;
    }

    if (joint_state.is_position_control_enabled)
    {
      if (joint_state.is_pid_enabled)
      {
        double setpoint = joint_state.position_command;
        if (interpolate_position_command_ && std::isfinite(joint_state.position_command_from) &&
            std::isfinite(joint_state.position_command_to))
        {
          setpoint = joint_state.position_command_from +
            alpha * (joint_state.position_command_to - joint_state.position_command_from);
        }
        double error = setpoint - mj_data_->qpos[joint_state.mj_pos_adr];
        double tau = joint_state.position_pid.computeCommand(
          error, joint_state.pid_uses_physics_dt ? std::llround(mj_model_->opt.timestep * 1e9)
                                                 : period.nanoseconds());
        if (joint_state.pid_effort_limited)
        {
          tau = clamp(
            tau, -joint_state.joint_limits.max_effort, joint_state.joint_limits.max_effort);
        }
        mj_data_->qfrc_applied[joint_state.mj_vel_adr] = tau;
      }
      else
      {
        mj_data_->qpos[joint_state.mj_pos_adr] = joint_state.position_command;
      }
    }

    if (joint_state.is_velocity_control_enabled)
    {
      if (joint_state.is_pid_enabled)
      {
        double error = joint_state.velocity_command - mj_data_->qvel[joint_state.mj_vel_adr];
        mj_data_->qfrc_applied[joint_state.mj_vel_adr] =
          joint_state.velocity_pid.computeCommand(error, period.nanoseconds());
        ;
      }
      else
      {
        mj_data_->qvel[joint_state.mj_vel_adr] = joint_state.velocity_command;
      }
    }

    if (joint_state.is_effort_control_enabled)
    {
      double min_eff, max_eff;
      min_eff = joint_state.joint_limits.has_effort_limits
                  ? -1 * joint_state.joint_limits.max_effort
                  : std::numeric_limits<double>::lowest();
      min_eff = std::max(min_eff, joint_state.min_effort_command);

      max_eff = joint_state.joint_limits.has_effort_limits ? joint_state.joint_limits.max_effort
                                                           : std::numeric_limits<double>::max();
      max_eff = std::min(max_eff, joint_state.max_effort_command);

      mj_data_->qfrc_applied[joint_state.mj_vel_adr] =
        clamp(joint_state.effort_command, min_eff, max_eff);

      if (use_actuator_effort_command_ && joint_state.mj_actuator_id >= 0)
      {
        // Effort commands drive the MuJoCo motor through ctrl,
        // so actuator transmission and actuator force limits apply.
        mj_data_->ctrl[joint_state.mj_actuator_id] =
          mj_data_->qfrc_applied[joint_state.mj_vel_adr];
        mj_data_->qfrc_applied[joint_state.mj_vel_adr] = 0.0;
      }
    }
  }
  if (actuation_delay_ > 0.0)
  {
    set_command_values(latest_commands);
  }
  return hardware_interface::return_type::OK;
}

// May change every step (a model error blended in): the buffers are kept, so a growing delay keeps its history as
// long as it grows slower than time; a zero delay empties its buffer in read() / write().
void MujocoSystem::set_delays(double sensing, double actuation)
{
  sensing_delay_ = std::max(0.0, sensing);
  actuation_delay_ = std::max(0.0, actuation);
}

std::vector<double> MujocoSystem::sensed_values() const
{
  std::vector<double> values;
  for (const auto &joint : joint_states_)
  {
    values.insert(values.end(), {joint.position, joint.velocity, joint.effort});
  }
  for (const auto &imu : imu_sensor_data_)
  {
    const auto &q = imu.orientation.data;
    const auto &w = imu.angular_velocity.data;
    const auto &a = imu.linear_acceleration.data;
    values.insert(values.end(), {q.w(), q.x(), q.y(), q.z(), w.x(), w.y(), w.z(), a.x(), a.y(), a.z()});
  }
  for (const auto &ft : ft_sensor_data_)
  {
    const auto &f = ft.force.data;
    const auto &m = ft.torque.data;
    values.insert(values.end(), {f.x(), f.y(), f.z(), m.x(), m.y(), m.z()});
  }
  for (const auto &body : body_state_data_)
  {
    const auto &p = body.position;
    const auto &q = body.orientation;
    const auto &v = body.linear_velocity;
    const auto &w = body.angular_velocity;
    values.insert(values.end(), {p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z()});
  }
  return values;
}

void MujocoSystem::set_sensed_values(const std::vector<double> &values)
{
  std::size_t i = 0;
  for (auto &joint : joint_states_)
  {
    joint.position = values[i++];
    joint.velocity = values[i++];
    joint.effort = values[i++];
  }
  for (auto &imu : imu_sensor_data_)
  {
    imu.orientation.data = Eigen::Quaterniond(values[i], values[i + 1], values[i + 2], values[i + 3]);
    imu.angular_velocity.data = Eigen::Vector3d(values[i + 4], values[i + 5], values[i + 6]);
    imu.linear_acceleration.data = Eigen::Vector3d(values[i + 7], values[i + 8], values[i + 9]);
    i += 10;
  }
  for (auto &ft : ft_sensor_data_)
  {
    ft.force.data = Eigen::Vector3d(values[i], values[i + 1], values[i + 2]);
    ft.torque.data = Eigen::Vector3d(values[i + 3], values[i + 4], values[i + 5]);
    i += 6;
  }
  for (auto &body : body_state_data_)
  {
    body.position = Eigen::Vector3d(values[i], values[i + 1], values[i + 2]);
    body.orientation = Eigen::Quaterniond(values[i + 3], values[i + 4], values[i + 5], values[i + 6]);
    body.linear_velocity = Eigen::Vector3d(values[i + 7], values[i + 8], values[i + 9]);
    body.angular_velocity = Eigen::Vector3d(values[i + 10], values[i + 11], values[i + 12]);
    i += 13;
  }
}

std::vector<double> MujocoSystem::command_values() const
{
  std::vector<double> values;
  for (const auto &joint : joint_states_)
  {
    values.insert(
      values.end(), {joint.position_command, joint.velocity_command, joint.effort_command, joint.pd_kp, joint.pd_kd});
  }
  return values;
}

void MujocoSystem::set_command_values(const std::vector<double> &values)
{
  std::size_t i = 0;
  for (auto &joint : joint_states_)
  {
    joint.position_command = values[i++];
    joint.velocity_command = values[i++];
    joint.effort_command = values[i++];
    joint.pd_kp = values[i++];
    joint.pd_kd = values[i++];
  }
}

bool MujocoSystem::init_sim(
  mjModel *mujoco_model, mjData *mujoco_data, const urdf::Model &urdf_model,
  const hardware_interface::HardwareInfo &hardware_info)
{
  mj_model_ = mujoco_model;
  mj_data_ = mujoco_data;

  logger_ = rclcpp::get_logger("mujoco_system");

  const auto effort_mode_it =
    hardware_info.hardware_parameters.find("mujoco_effort_command_mode");
  if (effort_mode_it != hardware_info.hardware_parameters.end())
  {
    const auto effort_mode = lower_copy(effort_mode_it->second);
    use_actuator_effort_command_ = effort_mode == "actuator" || effort_mode == "ctrl";
  }
  RCLCPP_INFO(
    logger_, "Effort command mode: %s",
    use_actuator_effort_command_ ? "mujoco actuator ctrl" : "direct qfrc_applied");

  const auto interpolation_it =
    hardware_info.hardware_parameters.find("position_command_interpolation");
  interpolate_position_command_ = interpolation_it != hardware_info.hardware_parameters.end() &&
    lower_copy(interpolation_it->second) == "true";
  RCLCPP_INFO(
    logger_, "Position PID setpoint: %s",
    interpolate_position_command_ ? "interpolated across each controller period" : "stepped per controller tick");

  // Optional spawn height of the floating base, so a non-standing initial pose
  // (e.g. a crouch) can start with its feet on the floor rather than dropping
  // from the height the MJCF body was authored at.
  const auto base_height_it = hardware_info.hardware_parameters.find("initial_base_height");
  if (base_height_it != hardware_info.hardware_parameters.end() && !base_height_it->second.empty())
  {
    initial_base_height_ = std::stod(base_height_it->second);
  }
  // Optional spawn position along the floor, so a run can start part way along a course.
  for (const auto &[name, value] : {std::pair{"initial_base_x", &initial_base_x_},
                                    std::pair{"initial_base_y", &initial_base_y_}})
  {
    const auto it = hardware_info.hardware_parameters.find(name);
    if (it != hardware_info.hardware_parameters.end() && !it->second.empty())
    {
      *value = std::stod(it->second);
    }
  }

  register_joints(urdf_model, hardware_info);
  register_sensors(urdf_model, hardware_info);

  set_initial_pose();
  return true;
}

void MujocoSystem::register_joints(
  const urdf::Model &urdf_model, const hardware_interface::HardwareInfo &hardware_info)
{
  joint_states_.resize(hardware_info.joints.size());

  for (size_t joint_index = 0; joint_index < hardware_info.joints.size(); joint_index++)
  {
    auto joint = hardware_info.joints.at(joint_index);
    int mujoco_joint_id = mj_name2id(mj_model_, mjtObj::mjOBJ_JOINT, joint.name.c_str());
    if (mujoco_joint_id == -1)
    {
      RCLCPP_ERROR_STREAM(
        logger_, "Failed to find joint in mujoco model, joint name: " << joint.name);
      continue;
    }

    // save information in joint_states_ variable
    JointState joint_state;
    joint_state.name = joint.name;
    joint_state.mj_joint_type = mj_model_->jnt_type[mujoco_joint_id];
    joint_state.mj_pos_adr = mj_model_->jnt_qposadr[mujoco_joint_id];
    joint_state.mj_vel_adr = mj_model_->jnt_dofadr[mujoco_joint_id];

    for (int actuator_id = 0; actuator_id < mj_model_->nu; ++actuator_id)
    {
      if (mj_model_->actuator_trntype[actuator_id] == mjTRN_JOINT &&
        mj_model_->actuator_trnid[2 * actuator_id] == mujoco_joint_id)
      {
        joint_state.mj_actuator_id = actuator_id;
        break;
      }
    }

    joint_states_.at(joint_index) = joint_state;
    JointState &last_joint_state = joint_states_.at(joint_index);

    // get joint limit from urdf
    get_joint_limits(urdf_model.getJoint(last_joint_state.name), last_joint_state.joint_limits);

    // check if mimicked
    if (joint.parameters.find("mimic") != joint.parameters.end())
    {
      const auto mimicked_joint = joint.parameters.at("mimic");
      const auto mimicked_joint_it = std::find_if(
        hardware_info.joints.begin(), hardware_info.joints.end(),
        [&mimicked_joint](const hardware_interface::ComponentInfo &info)
        { return info.name == mimicked_joint; });
      if (mimicked_joint_it == hardware_info.joints.end())
      {
        throw std::runtime_error(std::string("Mimicked joint '") + mimicked_joint + "' not found");
      }
      last_joint_state.is_mimic = true;
      last_joint_state.mimicked_joint_index =
        std::distance(hardware_info.joints.begin(), mimicked_joint_it);

      auto param_it = joint.parameters.find("multiplier");
      if (param_it != joint.parameters.end())
      {
        last_joint_state.mimic_multiplier = std::stod(joint.parameters.at("multiplier"));
      }
      else
      {
        last_joint_state.mimic_multiplier = 1.0;
      }
    }

    auto get_initial_value = [this](const hardware_interface::InterfaceInfo &interface_info)
    {
      if (!interface_info.initial_value.empty())
      {
        double value = std::stod(interface_info.initial_value);
        return value;
      }
      else
      {
        return 0.0;
      }
    };

    // state interfaces
    for (const auto &state_if : joint.state_interfaces)
    {
      if (state_if.name == hardware_interface::HW_IF_POSITION)
      {
        state_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_POSITION, &last_joint_state.position);
        last_joint_state.position = get_initial_value(state_if);
      }
      else if (state_if.name == hardware_interface::HW_IF_VELOCITY)
      {
        state_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_VELOCITY, &last_joint_state.velocity);
        last_joint_state.velocity = get_initial_value(state_if);
      }
      else if (state_if.name == hardware_interface::HW_IF_EFFORT)
      {
        state_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_EFFORT, &last_joint_state.effort);
        last_joint_state.effort = get_initial_value(state_if);
      }
    }

    auto get_min_value = [this](const hardware_interface::InterfaceInfo &interface_info)
    {
      if (!interface_info.min.empty())
      {
        double value = std::stod(interface_info.min);
        return value;
      }
      else
      {
        return -1 * std::numeric_limits<double>::max();
      }
    };

    auto get_max_value = [this](const hardware_interface::InterfaceInfo &interface_info)
    {
      if (!interface_info.max.empty())
      {
        double value = std::stod(interface_info.max);
        return value;
      }
      else
      {
        return std::numeric_limits<double>::max();
      }
    };

    // command interfaces
    // overwrite joint limit with min/max value
    for (const auto &command_if : joint.command_interfaces)
    {
      if (command_if.name.find(hardware_interface::HW_IF_POSITION) != std::string::npos)
      {
        command_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_POSITION, &last_joint_state.position_command);
        last_joint_state.is_position_control_enabled = true;
        last_joint_state.position_command = last_joint_state.position;
        // TODO(sangteak601): These are not used at all. Potentially can be removed.
        last_joint_state.min_position_command = get_min_value(command_if);
        last_joint_state.max_position_command = get_max_value(command_if);
      }
      else if (command_if.name.find(hardware_interface::HW_IF_VELOCITY) != std::string::npos)
      {
        command_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_VELOCITY, &last_joint_state.velocity_command);
        last_joint_state.is_velocity_control_enabled = true;
        last_joint_state.velocity_command = last_joint_state.velocity;
        // TODO(sangteak601): These are not used at all. Potentially can be removed.
        last_joint_state.min_velocity_command = get_min_value(command_if);
        last_joint_state.max_velocity_command = get_max_value(command_if);
      }
      else if (command_if.name == hardware_interface::HW_IF_EFFORT)
      {
        command_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_EFFORT, &last_joint_state.effort_command);
        last_joint_state.is_effort_control_enabled = true;
        last_joint_state.effort_command = last_joint_state.effort;
        last_joint_state.min_effort_command = get_min_value(command_if);
        last_joint_state.max_effort_command = get_max_value(command_if);
      }
      else if (command_if.name == "kp")
      {
        // effort_pd servo gains, initialised from effort_pd_kp / effort_pd_kd below.
        command_interfaces_.emplace_back(joint.name, "kp", &last_joint_state.pd_kp);
      }
      else if (command_if.name == "kd")
      {
        command_interfaces_.emplace_back(joint.name, "kd", &last_joint_state.pd_kd);
      }

      if (command_if.name.find("_pid") != std::string::npos)
      {
        last_joint_state.is_pid_enabled = true;
      }
    }

    // Get PID gains, if needed
    if (last_joint_state.is_pid_enabled)
    {
      const auto physics_dt_it = joint.parameters.find("position_pid_physics_dt");
      last_joint_state.pid_uses_physics_dt =
        physics_dt_it != joint.parameters.end() && physics_dt_it->second == "true";
      const auto effort_limit_it = joint.parameters.find("position_pid_effort_limit");
      last_joint_state.pid_effort_limited =
        effort_limit_it != joint.parameters.end() && effort_limit_it->second == "true";
      if (last_joint_state.pid_effort_limited && !(last_joint_state.joint_limits.max_effort > 0.0))
      {
        RCLCPP_WARN_STREAM(
          logger_, "position_pid_effort_limit is set for joint '"
                     << joint.name
                     << "', but its URDF joint has no effort limit; the PID output is not clamped.");
        last_joint_state.pid_effort_limited = false;
      }
      last_joint_state.position_pid = get_pid_gains(joint, hardware_interface::HW_IF_POSITION);
      last_joint_state.velocity_pid = get_pid_gains(joint, hardware_interface::HW_IF_VELOCITY);
    }

    // effort_pd joint action mode: position/velocity/effort commands feed a PD + feedforward
    // servo evaluated every physics step against the live MuJoCo state (legacy humanoid MPC
    // actuator emulation). Marked explicitly so plain effort/position joints are unaffected.
    const auto effort_pd_it = joint.parameters.find("effort_pd");
    if (effort_pd_it != joint.parameters.end() && effort_pd_it->second == "true")
    {
      last_joint_state.is_effort_pd_enabled = true;
      last_joint_state.is_position_control_enabled = false;
      last_joint_state.is_velocity_control_enabled = false;
      last_joint_state.is_effort_control_enabled = false;
      const auto kp_it = joint.parameters.find("effort_pd_kp");
      const auto kd_it = joint.parameters.find("effort_pd_kd");
      last_joint_state.pd_kp = kp_it != joint.parameters.end() ? std::stod(kp_it->second) : 0.0;
      last_joint_state.pd_kd = kd_it != joint.parameters.end() ? std::stod(kd_it->second) : 0.0;
      const auto ka_it = joint.parameters.find("effort_pd_ka");
      const auto cutoff_it = joint.parameters.find("effort_pd_ka_cutoff");
      last_joint_state.pd_ka = ka_it != joint.parameters.end() ? std::stod(ka_it->second) : 0.0;
      if (cutoff_it != joint.parameters.end())
      {
        last_joint_state.pd_ka_cutoff = std::stod(cutoff_it->second);
      }
      if (last_joint_state.pd_ka > 0.0)
      {
        if (!(last_joint_state.pd_ka_cutoff > 0.0))
        {
          RCLCPP_WARN_STREAM(logger_, "effort_pd_ka_cutoff of joint '" << joint.name
                                                                       << "' must be positive; using 100 Hz.");
          last_joint_state.pd_ka_cutoff = 100.0;
        }
        RCLCPP_INFO(logger_, "Joint '%s': effort_pd ka %.4g, velocity error rate low-passed at %.4g Hz",
                    joint.name.c_str(), last_joint_state.pd_ka, last_joint_state.pd_ka_cutoff);
      }
      last_joint_state.position_command = last_joint_state.position;
      last_joint_state.velocity_command = 0.0;
      last_joint_state.effort_command = 0.0;
    }
  }
}

void MujocoSystem::add_viewer_geoms(mjvScene *scene, const ViewerOverlay &overlay)
{
  for (auto &lidar : lidars_)
  {
    lidar->add_viewer_geoms(mj_model_, mj_data_, scene, overlay);
  }
}

bool MujocoSystem::register_lidar(const hardware_interface::ComponentInfo &sensor)
{
  const auto fail = [this, &sensor](const std::string &why)
  {
    RCLCPP_ERROR_STREAM(logger_, "Lidar sensor '" << sensor.name << "' not registered: " << why);
    return false;
  };
  const auto param = [&sensor](const std::string &key, const std::string &fallback)
  { return get_sensor_param_or_default(sensor, key, fallback); };

  LidarConfig config;
  config.name = sensor.name;
  config.site_name =
    param(PARAM_MUJOCO_SITE_NAME, strip_suffix_after_last_underscore(sensor.name));
  config.frame_id = param("frame_id", config.site_name);
  config.topic = param("topic", sensor.name + "/points");

  // An explicit file wins; otherwise a named pattern shipped with this package.
  std::string pattern;
  if (has_sensor_param(sensor, PARAM_LIDAR_SCAN_PATTERN_FILE))
  {
    config.pattern_file = sensor.parameters.at(PARAM_LIDAR_SCAN_PATTERN_FILE);
  }
  else
  {
    pattern = param(PARAM_LIDAR_SCAN_PATTERN, "mid360");
    try
    {
      config.pattern_file = ament_index_cpp::get_package_share_directory("mujoco_ros2_control") +
                            "/lidar_patterns/" + pattern + ".npy";
    }
    catch (const std::exception &e)
    {
      return fail(std::string("cannot locate the mujoco_ros2_control share directory: ") + e.what());
    }
  }

  // Defaults are the Livox Mid-360's: 200k points/s at 10 Hz, 0.1-40 m.
  try
  {
    config.frame_rate = std::stod(param("frame_rate", "10.0"));
    config.points_per_frame = std::stoi(param("points_per_frame", "20000"));
    config.min_range = std::stod(param("min_range", "0.1"));
    config.max_range = std::stod(param("max_range", "40.0"));
    config.range_noise_stddev = std::stod(param("range_noise_stddev", "0.0"));
    config.seed = static_cast<unsigned int>(std::stoul(param("seed", "0")));
    config.intensity = std::stof(param("intensity", "100.0"));
    config.state_sectors = std::stoi(param("state_sectors", "0"));
    config.qos_depth = std::stoi(param("qos_depth", "5"));
    // The Mid-360 pattern fires its 4 lasers together, interleaved point by point.
    config.lines = std::stoi(param("lines", pattern == "mid360" ? "4" : "1"));
    config.viewer_max_points = std::stoi(param("viewer_max_points", "2000"));
    config.viewer_voxel = std::stod(param("viewer_voxel", "0.0"));
    config.viewer_point_radius = std::stod(param("viewer_point_radius", "0.01"));
  }
  catch (const std::exception &)
  {
    return fail("a numeric parameter could not be parsed");
  }
  config.viewer_crop_body = param("viewer_crop_body", "");
  if (!parse_numbers(param("viewer_crop_boxes", ""), config.viewer_crop_boxes))
  {
    return fail("viewer_crop_boxes must be numbers, 6 per box (xmin ymin zmin xmax ymax zmax)");
  }
  std::vector<double> height_range;
  if (!parse_numbers(param("viewer_height_range", ""), height_range) ||
      (!height_range.empty() && height_range.size() != 2))
  {
    return fail("viewer_height_range must be two numbers (min max)");
  }
  if (height_range.size() == 2)
  {
    config.viewer_height_min = height_range[0];
    config.viewer_height_max = height_range[1];
  }
  const auto parse_bool = [&](const std::string &key, const std::string &fallback, bool &out)
  {
    const std::string value = lower_copy(param(key, fallback));
    if (value != "true" && value != "false" && value != "1" && value != "0")
    {
      return fail(key + " must be true or false, got '" + value + "'");
    }
    out = (value == "true" || value == "1");
    return true;
  };
  if (!parse_bool("filter_robot_hits", "true", config.filter_robot_hits) ||
      !parse_bool("viewer_robot_hits", "false", config.viewer_robot_hits))
  {
    return false;
  }

  auto lidar = std::make_unique<MujocoLidar>(config);
  std::string error;
  if (!lidar->init(mj_model_, error))
  {
    return fail(error);
  }

  auto &state = lidar->state();
  static const std::string kSectorPrefix = "sector_";
  static const std::string kSectorSuffix = ".min_range";
  for (const auto &state_if : sensor.state_interfaces)
  {
    const std::string &name = state_if.name;
    if (name == "frame_count")
    {
      state_interfaces_.emplace_back(sensor.name, name, &state.frame_count);
    }
    else if (name == "stamp")
    {
      state_interfaces_.emplace_back(sensor.name, name, &state.stamp);
    }
    else if (name == "num_points")
    {
      state_interfaces_.emplace_back(sensor.name, name, &state.num_points);
    }
    else if (name == "min_range")
    {
      state_interfaces_.emplace_back(sensor.name, name, &state.min_range);
    }
    else if (
      name.size() > kSectorPrefix.size() + kSectorSuffix.size() &&
      name.compare(0, kSectorPrefix.size(), kSectorPrefix) == 0 &&
      name.compare(name.size() - kSectorSuffix.size(), kSectorSuffix.size(), kSectorSuffix) == 0)
    {
      const std::string index = name.substr(
        kSectorPrefix.size(), name.size() - kSectorPrefix.size() - kSectorSuffix.size());
      size_t sector = std::numeric_limits<size_t>::max();
      try
      {
        sector = std::stoul(index);
      }
      catch (const std::exception &)
      {
      }
      if (sector >= state.sector_min_range.size())
      {
        RCLCPP_ERROR_STREAM(
          logger_, "Lidar sensor '" << sensor.name << "': state interface '" << name
                                    << "' is outside state_sectors = "
                                    << state.sector_min_range.size());
        continue;
      }
      state_interfaces_.emplace_back(sensor.name, name, &state.sector_min_range[sector]);
    }
    else
    {
      RCLCPP_WARN_STREAM(
        logger_, "Lidar sensor '" << sensor.name << "': unknown state interface '" << name
                                  << "' (expected frame_count, stamp, num_points, min_range, "
                                     "sector_<i>.min_range)");
    }
  }

  lidars_.push_back(std::move(lidar));
  return true;
}

void MujocoSystem::register_sensors(
  const urdf::Model & /* urdf_model */, const hardware_interface::HardwareInfo &hardware_info)
{
  body_state_data_.reserve(hardware_info.sensors.size());
  contact_wrench_data_.reserve(hardware_info.sensors.size());  // interfaces point into it
  ft_sensor_data_.reserve(hardware_info.sensors.size());
  imu_sensor_data_.reserve(hardware_info.sensors.size());

  for (size_t sensor_index = 0; sensor_index < hardware_info.sensors.size(); sensor_index++)
  {
    auto sensor = hardware_info.sensors.at(sensor_index);
    const std::string sensor_base_name = strip_suffix_after_last_underscore(sensor.name);
    const bool has_explicit_ft_mapping =
      has_sensor_param(sensor, PARAM_MUJOCO_FORCE_SENSOR_NAME) &&
      has_sensor_param(sensor, PARAM_MUJOCO_TORQUE_SENSOR_NAME);
    const bool has_explicit_imu_mapping =
      has_sensor_param(sensor, PARAM_MUJOCO_QUAT_SENSOR_NAME) &&
      has_sensor_param(sensor, PARAM_MUJOCO_GYRO_SENSOR_NAME) &&
      has_sensor_param(sensor, PARAM_MUJOCO_ACCEL_SENSOR_NAME);
    const bool has_body_state_mapping = has_sensor_param(sensor, PARAM_MUJOCO_BODY_NAME);

    if (has_sensor_param(sensor, PARAM_MUJOCO_CONTACT_BODY_NAME))
    {
      register_contact_wrench(sensor);
    }

    else if (has_body_state_mapping)
    {
      BodyStateData sensor_data;
      sensor_data.name = sensor.name;
      sensor_data.body_name = sensor.parameters.at(PARAM_MUJOCO_BODY_NAME);
      sensor_data.mj_body_id = mj_name2id(mj_model_, mjOBJ_BODY, sensor_data.body_name.c_str());

      if (sensor_data.mj_body_id == -1)
      {
        RCLCPP_ERROR_STREAM(
          logger_,
          "Failed to find MuJoCo body for body-state sensor, sensor name: "
            << sensor.name << ", body name: " << sensor_data.body_name);
        continue;
      }

      body_state_data_.push_back(sensor_data);
      auto &last_sensor_data = body_state_data_.back();

      for (const auto &state_if : sensor.state_interfaces)
      {
        if (state_if.name == "position.x")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.position.x());
        }
        else if (state_if.name == "position.y")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.position.y());
        }
        else if (state_if.name == "position.z")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.position.z());
        }
        else if (state_if.name == "orientation.w")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.orientation.w());
        }
        else if (state_if.name == "orientation.x")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.orientation.x());
        }
        else if (state_if.name == "orientation.y")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.orientation.y());
        }
        else if (state_if.name == "orientation.z")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.orientation.z());
        }
        else if (state_if.name == "linear_velocity.x")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.linear_velocity.x());
        }
        else if (state_if.name == "linear_velocity.y")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.linear_velocity.y());
        }
        else if (state_if.name == "linear_velocity.z")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.linear_velocity.z());
        }
        else if (state_if.name == "angular_velocity.x")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.angular_velocity.x());
        }
        else if (state_if.name == "angular_velocity.y")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.angular_velocity.y());
        }
        else if (state_if.name == "angular_velocity.z")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.angular_velocity.z());
        }
      }
    }

    else if (
      has_sensor_param(sensor, PARAM_LIDAR_SCAN_PATTERN) ||
      has_sensor_param(sensor, PARAM_LIDAR_SCAN_PATTERN_FILE) ||
      sensor.name.find("_lidar") != std::string::npos)
    {
      register_lidar(sensor);
    }

    else if (has_explicit_ft_mapping || sensor.name.find("_fts") != std::string::npos)
    {
      FTSensorData sensor_data;
      sensor_data.name = sensor.name;
      sensor_data.force.name = get_sensor_param_or_default(
        sensor, PARAM_MUJOCO_FORCE_SENSOR_NAME, sensor_base_name + "_force");
      sensor_data.torque.name = get_sensor_param_or_default(
        sensor, PARAM_MUJOCO_TORQUE_SENSOR_NAME, sensor_base_name + "_torque");

      int force_sensor_id = mj_name2id(mj_model_, mjOBJ_SENSOR, sensor_data.force.name.c_str());
      int torque_sensor_id = mj_name2id(mj_model_, mjOBJ_SENSOR, sensor_data.torque.name.c_str());

      if (force_sensor_id == -1 || torque_sensor_id == -1)
      {
        RCLCPP_ERROR_STREAM(
          logger_,
          "Failed to find force/torque sensor in mujoco model, sensor name: " << sensor.name);
        continue;
      }

      sensor_data.force.mj_sensor_index = mj_model_->sensor_adr[force_sensor_id];
      sensor_data.torque.mj_sensor_index = mj_model_->sensor_adr[torque_sensor_id];

      ft_sensor_data_.push_back(sensor_data);
      auto &last_sensor_data = ft_sensor_data_.back();

      for (const auto &state_if : sensor.state_interfaces)
      {
        if (state_if.name == "force.x")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.force.data.x());
        }
        else if (state_if.name == "force.y")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.force.data.y());
        }
        else if (state_if.name == "force.z")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.force.data.z());
        }
        else if (state_if.name == "torque.x")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.torque.data.x());
        }
        else if (state_if.name == "torque.y")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.torque.data.y());
        }
        else if (state_if.name == "torque.z")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.torque.data.z());
        }
      }
    }

    else if (has_explicit_imu_mapping || sensor.name.find("_imu") != std::string::npos)
    {
      IMUSensorData sensor_data;
      sensor_data.name = sensor.name;
      sensor_data.orientation.name = get_sensor_param_or_default(
        sensor, PARAM_MUJOCO_QUAT_SENSOR_NAME, sensor_base_name + "_quat");
      sensor_data.angular_velocity.name = get_sensor_param_or_default(
        sensor, PARAM_MUJOCO_GYRO_SENSOR_NAME, sensor_base_name + "_gyro");
      sensor_data.linear_acceleration.name = get_sensor_param_or_default(
        sensor, PARAM_MUJOCO_ACCEL_SENSOR_NAME, sensor_base_name + "_accel");

      int quat_id = mj_name2id(mj_model_, mjOBJ_SENSOR, sensor_data.orientation.name.c_str());
      int gyro_id = mj_name2id(mj_model_, mjOBJ_SENSOR, sensor_data.angular_velocity.name.c_str());
      int accel_id =
        mj_name2id(mj_model_, mjOBJ_SENSOR, sensor_data.linear_acceleration.name.c_str());

      if (quat_id == -1 || gyro_id == -1 || accel_id == -1)
      {
        RCLCPP_ERROR_STREAM(
          logger_, "Failed to find IMU sensor in mujoco model, sensor name: " << sensor.name);
        continue;
      }

      sensor_data.orientation.mj_sensor_index = mj_model_->sensor_adr[quat_id];
      sensor_data.angular_velocity.mj_sensor_index = mj_model_->sensor_adr[gyro_id];
      sensor_data.linear_acceleration.mj_sensor_index = mj_model_->sensor_adr[accel_id];

      imu_sensor_data_.push_back(sensor_data);
      auto &last_sensor_data = imu_sensor_data_.back();

      for (const auto &state_if : sensor.state_interfaces)
      {
        if (state_if.name == "orientation.x")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.orientation.data.x());
        }
        else if (state_if.name == "orientation.y")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.orientation.data.y());
        }
        else if (state_if.name == "orientation.z")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.orientation.data.z());
        }
        else if (state_if.name == "orientation.w")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.orientation.data.w());
        }
        else if (state_if.name == "angular_velocity.x")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.angular_velocity.data.x());
        }
        else if (state_if.name == "angular_velocity.y")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.angular_velocity.data.y());
        }
        else if (state_if.name == "angular_velocity.z")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.angular_velocity.data.z());
        }
        else if (state_if.name == "linear_acceleration.x")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.linear_acceleration.data.x());
        }
        else if (state_if.name == "linear_acceleration.y")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.linear_acceleration.data.y());
        }
        else if (state_if.name == "linear_acceleration.z")
        {
          state_interfaces_.emplace_back(
            sensor.name, state_if.name, &last_sensor_data.linear_acceleration.data.z());
        }
      }
    }
  }
}

bool MujocoSystem::register_contact_wrench(const hardware_interface::ComponentInfo &sensor)
{
  ContactWrenchData data;
  data.name = sensor.name;
  data.body_name = sensor.parameters.at(PARAM_MUJOCO_CONTACT_BODY_NAME);
  data.mj_body_id = mj_name2id(mj_model_, mjOBJ_BODY, data.body_name.c_str());
  if (data.mj_body_id < 0)
  {
    RCLCPP_ERROR_STREAM(
      logger_, "Contact-wrench sensor '" << sensor.name << "': no MuJoCo body '" << data.body_name
                                         << "'");
    return false;
  }
  const std::string frame =
    lower_copy(get_sensor_param_or_default(sensor, PARAM_MUJOCO_CONTACT_FRAME, "world"));
  if (frame != "world" && frame != "body")
  {
    RCLCPP_ERROR_STREAM(
      logger_, "Contact-wrench sensor '" << sensor.name << "': " << PARAM_MUJOCO_CONTACT_FRAME
                                         << " must be 'world' or 'body', got '" << frame << "'");
    return false;
  }
  data.body_frame = (frame == "body");
  data.contact_threshold =
    std::stod(get_sensor_param_or_default(sensor, PARAM_MUJOCO_CONTACT_THRESHOLD, "1.0"));
  const bool subtree = lower_copy(get_sensor_param_or_default(
                         sensor, PARAM_MUJOCO_CONTACT_INCLUDE_SUBTREE, "true")) != "false";

  // Bodies are numbered parents first, so one forward pass marks a whole subtree.
  data.member.assign(static_cast<size_t>(mj_model_->nbody), 0);
  data.member[static_cast<size_t>(data.mj_body_id)] = 1;
  if (subtree)
  {
    for (int body = data.mj_body_id + 1; body < mj_model_->nbody; ++body)
    {
      data.member[static_cast<size_t>(body)] =
        data.member[static_cast<size_t>(mj_model_->body_parentid[body])];
    }
  }

  contact_wrench_data_.push_back(data);
  auto &last = contact_wrench_data_.back();
  for (const auto &state_if : sensor.state_interfaces)
  {
    double *value = nullptr;
    if (state_if.name == "force.x") value = &last.force.x();
    else if (state_if.name == "force.y") value = &last.force.y();
    else if (state_if.name == "force.z") value = &last.force.z();
    else if (state_if.name == "torque.x") value = &last.torque.x();
    else if (state_if.name == "torque.y") value = &last.torque.y();
    else if (state_if.name == "torque.z") value = &last.torque.z();
    else if (state_if.name == "normal_force") value = &last.normal_force;
    else if (state_if.name == "contact") value = &last.contact;
    if (value == nullptr)
    {
      RCLCPP_WARN_STREAM(
        logger_, "Contact-wrench sensor '" << sensor.name << "': unknown state interface '"
                                           << state_if.name << "' ignored");
      continue;
    }
    state_interfaces_.emplace_back(sensor.name, state_if.name, value);
  }
  return true;
}

void MujocoSystem::post_step()
{
  // The force each physics step integrated (qfrc_actuator is computed in mj_step2, qfrc_applied was
  // set by write() before it), so read() can report the mean over the controller period.
  for (auto &joint_state : joint_states_)
  {
    joint_state.effort_sum += mj_data_->qfrc_actuator[joint_state.mj_vel_adr] +
      mj_data_->qfrc_applied[joint_state.mj_vel_adr];
    ++joint_state.effort_steps;
  }
  update_contact_wrench_data();
}

void MujocoSystem::update_contact_wrench_data()
{
  for (auto &data : contact_wrench_data_)
  {
    const Eigen::Vector3d origin(mj_data_->xpos + 3 * data.mj_body_id);
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque = Eigen::Vector3d::Zero();
    double normal_force = 0.0;
    for (int i = 0; i < mj_data_->ncon; ++i)
    {
      const mjContact &con = mj_data_->contact[i];
      if (con.exclude != 0 || con.efc_address < 0 || con.geom[0] < 0 || con.geom[1] < 0)
      {
        continue;
      }
      const bool in1 = data.member[static_cast<size_t>(mj_model_->geom_bodyid[con.geom[0]])];
      const bool in2 = data.member[static_cast<size_t>(mj_model_->geom_bodyid[con.geom[1]])];
      if (in1 == in2)
      {
        continue;  // not touching the set, or a contact inside it
      }
      // mj_contactForce gives the force geom1 exerts on geom2 in the contact frame, whose rows
      // are the normal (pointing from geom1 to geom2) and the two tangents.
      mjtNum local[6];
      mj_contactForce(mj_model_, mj_data_, i, local);
      const Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>> frame(con.frame);
      const double sign = in2 ? 1.0 : -1.0;
      const Eigen::Vector3d f = sign * frame.transpose() * Eigen::Vector3d(local[0], local[1], local[2]);
      const Eigen::Vector3d t = sign * frame.transpose() * Eigen::Vector3d(local[3], local[4], local[5]);
      force += f;
      torque += (Eigen::Vector3d(con.pos) - origin).cross(f) + t;
      normal_force += local[0];
    }
    if (data.body_frame)
    {
      const Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>> rotation(
        mj_data_->xmat + 9 * data.mj_body_id);
      force = rotation.transpose() * force;
      torque = rotation.transpose() * torque;
    }
    data.force = force;
    data.torque = torque;
    data.normal_force = normal_force;
    data.contact = normal_force > data.contact_threshold ? 1.0 : 0.0;
  }
}

void MujocoSystem::set_initial_pose()
{
  for (auto &joint_state : joint_states_)
  {
    mj_data_->qpos[joint_state.mj_pos_adr] = joint_state.position;
  }
  const std::optional<double> base_position[3] = {initial_base_x_, initial_base_y_, initial_base_height_};
  for (int j = 0; j < mj_model_->njnt; ++j)
  {
    if (mj_model_->jnt_type[j] == mjJNT_FREE)
    {
      for (int axis = 0; axis < 3; ++axis)
      {
        if (base_position[axis])
        {
          mj_data_->qpos[mj_model_->jnt_qposadr[j] + axis] = *base_position[axis];
        }
      }
      if (initial_base_x_ || initial_base_y_ || initial_base_height_)
      {
        RCLCPP_INFO(
          logger_, "Initial base position: %.4f %.4f %.4f m", mj_data_->qpos[mj_model_->jnt_qposadr[j]],
          mj_data_->qpos[mj_model_->jnt_qposadr[j] + 1], mj_data_->qpos[mj_model_->jnt_qposadr[j] + 2]);
      }
      break;
    }
  }
  mj_forward(mj_model_, mj_data_);
  update_body_state_data();
  update_contact_wrench_data();
}

void MujocoSystem::update_body_state_data()
{
  // Pose is world-aligned. Twist is expressed in the body-local frame,
  // matching the ground-truth odometry topic.
  for (auto &data : body_state_data_)
  {
    if (data.mj_body_id < 0)
    {
      continue;
    }

    const int body_id = data.mj_body_id;
    data.position.x() = mj_data_->xpos[3 * body_id + 0];
    data.position.y() = mj_data_->xpos[3 * body_id + 1];
    data.position.z() = mj_data_->xpos[3 * body_id + 2];

    data.orientation.w() = mj_data_->xquat[4 * body_id + 0];
    data.orientation.x() = mj_data_->xquat[4 * body_id + 1];
    data.orientation.y() = mj_data_->xquat[4 * body_id + 2];
    data.orientation.z() = mj_data_->xquat[4 * body_id + 3];
    data.orientation.normalize();

    mjtNum vel6[6] = {0};
    // XBODY matches xpos/xquat: BODY would use the COM and principal-inertia axes.
    mj_objectVelocity(mj_model_, mj_data_, mjOBJ_XBODY, body_id, vel6, /*flg_local=*/1);
    data.angular_velocity.x() = vel6[0];
    data.angular_velocity.y() = vel6[1];
    data.angular_velocity.z() = vel6[2];
    data.linear_velocity.x() = vel6[3];
    data.linear_velocity.y() = vel6[4];
    data.linear_velocity.z() = vel6[5];
  }
}

void MujocoSystem::get_joint_limits(
  urdf::JointConstSharedPtr urdf_joint, joint_limits::JointLimits &joint_limits)
{
  if (urdf_joint->limits)
  {
    joint_limits.min_position = urdf_joint->limits->lower;
    joint_limits.max_position = urdf_joint->limits->upper;
    joint_limits.max_velocity = urdf_joint->limits->velocity;
    joint_limits.max_effort = urdf_joint->limits->effort;
  }
}

control_toolbox::Pid MujocoSystem::get_pid_gains(
  const hardware_interface::ComponentInfo &joint_info, std::string command_interface)
{
  double kp, ki, kd, i_max, i_min;
  std::string key;
  key = command_interface + std::string(PARAM_KP);
  if (joint_info.parameters.find(key) != joint_info.parameters.end())
  {
    kp = std::stod(joint_info.parameters.at(key));
  }
  else
  {
    kp = 0.0;
  }

  key = command_interface + std::string(PARAM_KI);
  if (joint_info.parameters.find(key) != joint_info.parameters.end())
  {
    ki = std::stod(joint_info.parameters.at(key));
  }
  else
  {
    ki = 0.0;
  }

  key = command_interface + std::string(PARAM_KD);
  if (joint_info.parameters.find(key) != joint_info.parameters.end())
  {
    kd = std::stod(joint_info.parameters.at(key));
  }
  else
  {
    kd = 0.0;
  }

  bool enable_anti_windup = false;
  key = command_interface + std::string(PARAM_I_MAX);
  if (joint_info.parameters.find(key) != joint_info.parameters.end())
  {
    i_max = std::stod(joint_info.parameters.at(key));
    enable_anti_windup = true;
  }
  else
  {
    i_max = std::numeric_limits<double>::max();
  }

  key = command_interface + std::string(PARAM_I_MIN);
  if (joint_info.parameters.find(key) != joint_info.parameters.end())
  {
    i_min = std::stod(joint_info.parameters.at(key));
    enable_anti_windup = true;
  }
  else
  {
    i_min = std::numeric_limits<double>::lowest();
  }

  return control_toolbox::Pid(kp, ki, kd, i_max, i_min, enable_anti_windup);
}
}  // namespace mujoco_ros2_control

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  mujoco_ros2_control::MujocoSystem, mujoco_ros2_control::MujocoSystemInterface)
