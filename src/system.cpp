#include "cubemars_hardware/system.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cubemars_hardware
{
namespace
{
constexpr double kDefaultMaxCurrent = 18.0;
constexpr double kDefaultMaxTorque = 18.0;
// Servo-mode status frames are sent with extended ID 0x2900 | driver_id.
constexpr std::uint32_t kStatusFrameMask = 0xFFFFU;
constexpr std::uint32_t kStatusFrameBase = 0x2900U;
// Assumption pending firmware 2.0 verification: status current is int16 in 0.01 A units,
// valid range -6000..6000 (+-60 A), per manual v1.0.18, section 5.2.1.
constexpr double kMaxRawCurrent = 6000.0;
constexpr double kDefaultMaxVelocity = 300.0 * 2.0 * M_PI / 60.0;

double get_joint_limit(
  const hardware_interface::ComponentInfo & joint,
  const char * parameter,
  double default_value)
{
  if (joint.parameters.count(parameter) == 0) {
    return default_value;
  }
  const double value = std::stod(joint.parameters.at(parameter));
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string("invalid ") + parameter + " for joint " + joint.name);
  }
  return value;
}

std::chrono::milliseconds get_hardware_duration(
  const hardware_interface::HardwareInfo & info,
  const char * parameter,
  long long default_value)
{
  const auto it = info.hardware_parameters.find(parameter);
  if (it == info.hardware_parameters.end()) {
    return std::chrono::milliseconds(default_value);
  }

  std::size_t parsed_characters = 0;
  const long long value = std::stoll(it->second, &parsed_characters);
  if (parsed_characters != it->second.size() || value <= 0) {
    throw std::invalid_argument(std::string("invalid ") + parameter);
  }
  return std::chrono::milliseconds(value);
}

std::string csv_escape(const std::string & value)
{
  std::string escaped = "\"";
  for (const char character : value) {
    if (character == '"') {
      escaped += "\"\"";
    } else {
      escaped += character;
    }
  }
  escaped += '"';
  return escaped;
}
}

CubeMarsSystemHardware::~CubeMarsSystemHardware()
{
  // If the controller manager is shutdown via Ctrl + C
  on_cleanup(rclcpp_lifecycle::State());
}

hardware_interface::CallbackReturn CubeMarsSystemHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (
    hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.hardware_parameters.count("can_channel") != 0) {
    can_bus_ = std::stoi(info_.hardware_parameters.at("can_channel"));
  } else {
    RCLCPP_FATAL(
      rclcpp::get_logger("CubeMarsSystemHardware"),
      "No can_channel specified in URDF");
    return hardware_interface::CallbackReturn::ERROR;
  }

  try {
    torque_trip_duration_ = get_hardware_duration(info_, "torque_trip_duration_ms", 5000);
    peak_torque_trip_duration_ =
      get_hardware_duration(info_, "peak_torque_trip_duration_ms", 40);
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "%s", exception.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  hw_states_positions_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_states_velocities_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_states_efforts_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_states_temperatures_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_positions_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_velocities_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_accelerations_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_efforts_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  control_mode_.resize(info_.joints.size(), control_mode_t::UNDEFINED);
  position_unwrappers_.resize(info_.joints.size());
  torque_trip_monitors_.resize(info_.joints.size());

  for (const hardware_interface::ComponentInfo & joint : info_.joints)
  {
    if (joint.parameters.count("can_id") != 0 &&
      joint.parameters.count("kt") != 0 &&
      joint.parameters.count("pole_pairs") != 0 &&
      joint.parameters.count("gear_ratio") != 0)
    {
      const double torque_constant = std::stod(joint.parameters.at("kt"));
      const double gear_ratio = std::stod(joint.parameters.at("gear_ratio"));
      if (
        !std::isfinite(torque_constant) || torque_constant <= 0.0 ||
        !std::isfinite(gear_ratio) || gear_ratio <= 0.0)
      {
        RCLCPP_ERROR(
          rclcpp::get_logger("CubeMarsSystemHardware"),
          "kt and gear_ratio must be finite and positive for joint %s",
          joint.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }

      can_ids_.emplace_back(std::stoul(joint.parameters.at("can_id")));
      torque_constants_.emplace_back(torque_constant);
      double erpm_conversion = std::stoi(joint.parameters.at("pole_pairs")) * 
        gear_ratio * 60 / (2 * M_PI);
      erpm_conversions_.emplace_back(erpm_conversion);
      try {
        max_current_limits_.emplace_back(get_joint_limit(
          joint, "max_current", kDefaultMaxCurrent));
        max_torque_limits_.emplace_back(get_joint_limit(
          joint, "max_torque", kDefaultMaxTorque));
        continuous_torque_trip_limits_.emplace_back(std::max(
            max_torque_limits_.back(),
            torque_constant * gear_ratio * max_current_limits_.back()));
        peak_torque_limits_.emplace_back(get_joint_limit(
          joint, "peak_torque", continuous_torque_trip_limits_.back()));
        if (peak_torque_limits_.back() < continuous_torque_trip_limits_.back()) {
          throw std::invalid_argument(
                  "peak_torque must be greater than or equal to the continuous torque trip limit for joint " +
                  joint.name);
        }
        max_velocity_limits_.emplace_back(get_joint_limit(
          joint, "max_velocity", kDefaultMaxVelocity));
      } catch (const std::exception & exception) {
        RCLCPP_ERROR(
          rclcpp::get_logger("CubeMarsSystemHardware"),
          "%s", exception.what());
        return hardware_interface::CallbackReturn::ERROR;
      }

      if (joint.parameters.count("acc_limit") != 0 &&
        joint.parameters.count("vel_limit") != 0)
      {
        std::pair<std::int32_t, std::int32_t> limits;
        limits.first = std::stoi(joint.parameters.at("vel_limit")) / 10 * erpm_conversion;
        limits.second = std::stoi(joint.parameters.at("acc_limit")) / 10 * erpm_conversion;
        if (limits.first >= 32767 || limits.first <= 0)
        {
          RCLCPP_ERROR(
            rclcpp::get_logger("CubeMarsSystemHardware"),
            "velocity limit is not in range 0-32767: %d", limits.first);
          return hardware_interface::CallbackReturn::ERROR;
        }
        if (limits.second >= 32767 || limits.second <= 0)
        {
          RCLCPP_ERROR(
            rclcpp::get_logger("CubeMarsSystemHardware"),
            "acceleration limit is not in range 0-32767: %d", limits.second);
          return hardware_interface::CallbackReturn::ERROR;
        }
        limits_.emplace_back(limits);
      }
      else
      {
        limits_.emplace_back(std::make_pair(0, 0));
      }
    }
    else
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("CubeMarsSystemHardware"),
        "Missing parameters in URDF for %s", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.parameters.count("enc_off") != 0)
    {
      enc_offs_.emplace_back(std::stod(joint.parameters.at("enc_off")));
    }
    else
    {
      enc_offs_.emplace_back(0);
    }

    if (joint.parameters.count("read_only") != 0 && std::stoi(joint.parameters.at("read_only")) == 1)
    {
      read_only_.emplace_back(true);
    }
    else
    {
      read_only_.emplace_back(false);
    }
  }

  const auto log_path = info_.hardware_parameters.find("can_log_file");
  if (log_path != info_.hardware_parameters.end() && !log_path->second.empty()) {
    can_log_file_.open(log_path->second, std::ios::out | std::ios::app);
    if (!can_log_file_.is_open()) {
      RCLCPP_ERROR(
        rclcpp::get_logger("CubeMarsSystemHardware"),
        "Could not open CAN log file: %s", log_path->second.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    can_log_file_.seekp(0, std::ios::end);
    if (!can_log_file_) {
      RCLCPP_ERROR(
        rclcpp::get_logger("CubeMarsSystemHardware"),
        "Could not inspect CAN log file: %s", log_path->second.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (can_log_file_.tellp() == std::streampos(0)) {
      can_log_file_
        << "timestamp_utc,frame_index,can_id_hex,dlc,data_hex,joint,decode_status,"
        << "position_raw,position_deg,velocity_raw,velocity_rad_s,current_raw,current_a,"
        << "temperature_c,fault_code,estimated_torque_nm\n";
      can_log_file_.flush();
      if (!can_log_file_) {
        RCLCPP_ERROR(
          rclcpp::get_logger("CubeMarsSystemHardware"),
          "Could not write CAN log header to: %s", log_path->second.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    }

    RCLCPP_INFO(
      rclcpp::get_logger("CubeMarsSystemHardware"),
      "Logging received CAN frames to: %s", log_path->second.c_str());
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn CubeMarsSystemHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (auto & unwrapper : position_unwrappers_) {
    unwrapper.reset();
  }
  for (auto & monitor : torque_trip_monitors_) {
    monitor.reset();
  }

  const hardware_interface::CallbackReturn result = can_.connect(can_bus_, can_ids_, kStatusFrameMask)
                                                      ? hardware_interface::CallbackReturn::SUCCESS
                                                      : hardware_interface::CallbackReturn::FAILURE;

  RCLCPP_INFO(rclcpp::get_logger("CubeMarsSystemHardware"), "Communication active");

  return result;
}

hardware_interface::CallbackReturn CubeMarsSystemHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const bool can_disconnected = can_.disconnect();
  bool log_closed = true;
  if (can_log_file_.is_open()) {
    can_log_file_.flush();
    log_closed = static_cast<bool>(can_log_file_);
    can_log_file_.close();
  }

  if (!log_closed) {
    RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Failed to flush CAN log file.");
  }
  const hardware_interface::CallbackReturn result = can_disconnected && log_closed
                                                      ? hardware_interface::CallbackReturn::SUCCESS
                                                      : hardware_interface::CallbackReturn::FAILURE;

  RCLCPP_INFO(rclcpp::get_logger("CubeMarsSystemHardware"), "Communication closed");

  return result;
}

std::vector<hardware_interface::StateInterface>
CubeMarsSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_positions_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_states_velocities_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_states_efforts_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, "temperature", &hw_states_temperatures_[i]));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
CubeMarsSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_positions_[i]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_velocities_[i]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_ACCELERATION, &hw_commands_accelerations_[i]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_commands_efforts_[i]));
  }

  return command_interfaces;
}

hardware_interface::return_type CubeMarsSystemHardware::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  stop_modes_.clear();
  start_modes_.clear();

  stop_modes_.resize(info_.joints.size(), false);

  // Define allowed combination of command interfaces
  std::unordered_set<std::string> eff {"effort"};
  std::unordered_set<std::string> vel {"velocity"};
  std::unordered_set<std::string> pos {"position"};
  
  std::unordered_set<std::string> joint_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    // find stop modes
    for (std::string key : stop_interfaces)
    {
      RCLCPP_INFO(rclcpp::get_logger("CubeMarsSystemHardware"), "stop interface: %s", key.c_str());
      if (key.find(info_.joints[i].name) != std::string::npos)
      {
        stop_modes_[i] = true;
        break;
      }
    }

    // find start modes
    joint_interfaces.clear();
    for (std::string key : start_interfaces)
    {
      RCLCPP_INFO(rclcpp::get_logger("CubeMarsSystemHardware"), "start interface: %s", key.c_str());
      if (key.find(info_.joints[i].name) != std::string::npos)
      {
        joint_interfaces.insert(key.substr(key.find("/") + 1));
      }
    }
    if (joint_interfaces == eff)
    {
      start_modes_.push_back(CURRENT_LOOP);
    }
    else if (joint_interfaces == vel)
    {
      start_modes_.push_back(SPEED_LOOP);
    }
    else if (joint_interfaces == pos)
    {
      if (limits_[i].first == 0 || limits_[i].second == 0)
      {
        start_modes_.push_back(POSITION_LOOP);
      }
      else
      {
        start_modes_.push_back(POSITION_SPEED_LOOP);
      }
    }
    else if (joint_interfaces.empty())
    {
      if (stop_modes_[i])
      {
        start_modes_.push_back(UNDEFINED);
      }
      else
      {
        // don't change control mode
        start_modes_.push_back(control_mode_[i]);
      }
    }
    else
    {
      return hardware_interface::return_type::ERROR;
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type CubeMarsSystemHardware::perform_command_mode_switch(
  const std::vector<std::string> & /*start_interfaces*/,
  const std::vector<std::string> & /*stop_interfaces*/)
{
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    if (stop_modes_[i])
    {
      hw_commands_efforts_[i] = std::numeric_limits<double>::quiet_NaN();
      hw_commands_velocities_[i] = std::numeric_limits<double>::quiet_NaN();
      hw_commands_positions_[i] = std::numeric_limits<double>::quiet_NaN();
    }
    // switch control mode
    control_mode_[i] = start_modes_[i];
  }
  return hardware_interface::return_type::OK;
}


hardware_interface::CallbackReturn CubeMarsSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Re-anchor the multi-turn position on the first frame after activation.
  for (auto & unwrapper : position_unwrappers_) {
    unwrapper.reset();
  }
  for (auto & monitor : torque_trip_monitors_) {
    monitor.reset();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn CubeMarsSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type CubeMarsSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  bool all_ids[can_ids_.size()] = { false };
  std::uint32_t read_id;
  std::uint8_t read_data[8];
  std::uint8_t read_len;

  std::int16_t pos_int;

  // Poll independently of command transmission so read-only joints receive feedback.
  if (!can_.poll()) {
    return hardware_interface::return_type::ERROR;
  }

  // read all buffered CAN messages
  while (can_.read_nonblocking(read_id, read_data, read_len))
  {
    const std::uint32_t frame_id = read_id;
    const bool status_frame =
      read_len == 8 && (frame_id & 0xFF00U) == kStatusFrameBase;
    const std::uint32_t driver_id = frame_id & 0xFFU;
    if (can_log_file_.is_open()) {
      const auto it = status_frame ?
        std::find(can_ids_.begin(), can_ids_.end(), driver_id) : can_ids_.end();
      const std::size_t joint_index = it == can_ids_.end() ?
        can_ids_.size() : static_cast<std::size_t>(std::distance(can_ids_.begin(), it));

      std::int16_t raw_position = 0;
      std::int16_t raw_velocity = 0;
      std::int16_t raw_current = 0;
      std::uint8_t temperature = 0;
      std::uint8_t fault_code = 0;
      double estimated_torque = 0.0;
      bool has_estimated_torque = false;
      std::string decode_status = "ignored_non_status";

      if (status_frame) {
        raw_position = static_cast<std::int16_t>(
          static_cast<std::uint16_t>(read_data[0]) << 8 | read_data[1]);
        raw_velocity = static_cast<std::int16_t>(
          static_cast<std::uint16_t>(read_data[2]) << 8 | read_data[3]);
        raw_current = static_cast<std::int16_t>(
          static_cast<std::uint16_t>(read_data[4]) << 8 | read_data[5]);
        temperature = read_data[6];
        fault_code = read_data[7];

        if (fault_code != 0) {
          decode_status = "motor_fault";
        } else if (joint_index == can_ids_.size()) {
          decode_status = "unknown_motor";
        } else if (std::abs(static_cast<double>(raw_current)) > kMaxRawCurrent) {
          decode_status = "implausible_current";
        } else {
          decode_status = "accepted";
        }

        if (
          joint_index != can_ids_.size() &&
          std::abs(static_cast<double>(raw_current)) <= kMaxRawCurrent)
        {
          const double current_a = raw_current * 0.01;
          estimated_torque = current_a * torque_constants_[joint_index] *
            std::stod(info_.joints[joint_index].parameters.at("gear_ratio"));
          has_estimated_torque = true;
        }
      }

      const auto now = std::chrono::system_clock::now();
      const auto now_us =
        std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch());
      const std::time_t now_seconds = std::chrono::system_clock::to_time_t(now);
      std::tm utc_time{};
      gmtime_r(&now_seconds, &utc_time);

      std::ostringstream row;
      row << std::put_time(&utc_time, "%Y-%m-%dT%H:%M:%S") << '.'
          << std::setw(6) << std::setfill('0') << (now_us.count() % 1000000) << "Z,"
          << can_log_frame_index_++ << ",0x" << std::uppercase << std::hex << frame_id
          << std::dec << ',' << static_cast<unsigned int>(read_len) << ',';

      const std::size_t logged_bytes = std::min<std::size_t>(read_len, sizeof(read_data));
      for (std::size_t byte = 0; byte < logged_bytes; ++byte) {
        if (byte != 0) {
          row << ' ';
        }
        row << std::hex << std::setw(2) << std::setfill('0')
            << static_cast<unsigned int>(read_data[byte]);
      }

      row << std::dec << ',' << csv_escape(joint_index == can_ids_.size() ?
        std::string() : info_.joints[joint_index].name)
          << ',' << decode_status << ',';
      if (status_frame) {
        row << raw_position << ',' << std::fixed << std::setprecision(1)
            << raw_position * 0.1 << ',' << raw_velocity << ',';
        if (joint_index != can_ids_.size()) {
          row << std::setprecision(6)
              << raw_velocity * 10.0 / erpm_conversions_[joint_index];
        }
        row << ',' << raw_current << ',' << std::setprecision(2) << raw_current * 0.01
            << ',' << static_cast<unsigned int>(temperature) << ','
            << static_cast<unsigned int>(fault_code) << ',';
        if (has_estimated_torque) {
          row << std::setprecision(3) << estimated_torque;
        }
      } else {
        row << ",,,,,,,,";
      }
      row << '\n';
      can_log_file_ << row.str();
      if (!can_log_file_) {
        RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Failed to write CAN log row.");
        can_log_file_.close();
      }
    }

    // Only accept full 8-byte servo status frames (ID 0x29xx). Anything else (short frames,
    // other packet types sharing the low ID byte) would otherwise be decoded as garbage.
    if (!status_frame)
    {
      continue;
    }
    read_id = driver_id;
    if (read_data[7] != 0)
    {
      switch(read_data[7])
      {
        case 1:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Motor over-temperature fault.");
          break;
        case 2:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Over-current fault.");
          break;
        case 3:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Over-voltage fault.");
          break;
        case 4:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Under-voltage fault.");
          break;
        case 5:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Encoder fault.");
          break;
        case 6:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "MOSFET over-temperature fault.");
          break;
        case 7:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Motor stall.");
          break;
        default:
          break;
      }
      if (can_log_file_.is_open()) {
        can_log_file_.flush();
        if (!can_log_file_) {
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Failed to flush CAN log file.");
          can_log_file_.close();
        }
      }
      return hardware_interface::return_type::ERROR;
    }
    auto it = std::find(can_ids_.begin(), can_ids_.end(), read_id);
    if (it != can_ids_.end())
    {
      int i = std::distance(can_ids_.begin(), it);
      const std::int16_t raw_current = static_cast<std::int16_t>(read_data[4] << 8 | read_data[5]);
      if (std::abs(static_cast<double>(raw_current)) > kMaxRawCurrent)
      {
        RCLCPP_WARN(
          rclcpp::get_logger("CubeMarsSystemHardware"),
          "Dropping implausible frame joint %d: raw current %d, bytes %02x %02x %02x %02x %02x %02x %02x %02x",
          i, raw_current, read_data[0], read_data[1], read_data[2], read_data[3],
          read_data[4], read_data[5], read_data[6], read_data[7]);
        continue;
      }
      all_ids[i] = true;
      pos_int = static_cast<std::int16_t>(read_data[0] << 8 | read_data[1]);
      // Unwrap each frame in order into a continuous multi-turn position (0.1 deg counts);
      // converted to radians below.
      hw_states_positions_[i] = position_unwrappers_[i].update(pos_int);
      hw_states_temperatures_[i] = read_data[6];
      hw_states_velocities_[i] = std::int16_t (read_data[2] << 8 | read_data[3]);
      hw_states_efforts_[i] = raw_current;
    }
  }

  if (can_log_file_.is_open()) {
    can_log_file_.flush();
    if (!can_log_file_) {
      RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Failed to flush CAN log file.");
      can_log_file_.close();
    }
  }

  const auto sample_time = TorqueTripMonitor::Clock::now();

  // check if all CAN IDs have received a message
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    if (!all_ids[i])
    {
      RCLCPP_WARN(
        rclcpp::get_logger("CubeMarsSystemHardware"),
        "No CAN message received from CAN ID: %u. ",
        can_ids_[i]);
    }
    else
    {
      // Unit conversions
      hw_states_positions_[i] = hw_states_positions_[i] * 0.1 * M_PI / 180 - enc_offs_[i];
      hw_states_velocities_[i] = hw_states_velocities_[i] * 10 / erpm_conversions_[i];
      // Estimated output torque assumes the reported motor current is torque-producing current
      // and the gearbox has no losses; verify this status-field assumption for firmware 2.0.
      hw_states_efforts_[i] = hw_states_efforts_[i] * 0.01 * torque_constants_[i] *
        std::stod(info_.joints[i].parameters.at("gear_ratio"));
      const auto trip = torque_trip_monitors_[i].update(
        hw_states_efforts_[i], continuous_torque_trip_limits_[i], peak_torque_limits_[i], sample_time,
        torque_trip_duration_, peak_torque_trip_duration_);
      if (trip != TorqueTripMonitor::Trip::NONE)
      {
        RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"),
          "Joint %lu estimated torque %.2f Nm exceeded the %s torque trip threshold.",
          i, hw_states_efforts_[i],
          trip == TorqueTripMonitor::Trip::PEAK ? "peak" : "continuous");

        // Request zero current for the joint.
        std::uint8_t data[4] = {0, 0, 0, 0};
        if (!can_.write_message(can_ids_[i] | CURRENT_LOOP << 8, data, 4)) {
          RCLCPP_ERROR(
            rclcpp::get_logger("CubeMarsSystemHardware"),
            "Failed to send zero-current command for joint %lu.", i);
        }
        
        return hardware_interface::return_type::ERROR;
      }
      if (read_only_[i])
      {
        // RCLCPP_INFO(
        //   rclcpp::get_logger("CubeMarsSystemHardware"),
        //   "read states joint %lu: pos %f, spd %f, eff %f, temp %f",
        //   i, hw_states_positions_[i], hw_states_velocities_[i], hw_states_efforts_[i], hw_states_temperatures_[i]);
        RCLCPP_INFO(
          rclcpp::get_logger("CubeMarsSystemHardware"),
          "Joint %lu: pos: %f",
          i, hw_states_positions_[i]);

      }
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type CubeMarsSystemHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  const auto send_command =
    [this](std::size_t joint_index, std::uint32_t id, const std::uint8_t data[], std::uint8_t len) {
      RCLCPP_WARN(
        rclcpp::get_logger("CubeMarsSystemHardware"),
        "TX joint=%lu CAN ID=0x%03x len=%u data=%02x %02x %02x %02x",
        joint_index, id, len, data[0], data[1], data[2], data[3]);
      if (can_.write_message(id, data, len)) {
        return true;
      }
      RCLCPP_ERROR(
        rclcpp::get_logger("CubeMarsSystemHardware"),
        "Failed to transmit CAN command for joint %lu (ID 0x%03x).",
        joint_index, id);
      return false;
    };

  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    if (!read_only_[i])
    {
      switch (control_mode_[i])
      {
        case UNDEFINED:
        {
            RCLCPP_INFO(
              rclcpp::get_logger("CubeMarsSystemHardware"),
              "Nothing is using the hardware interface!");
            break;
        }
        case CURRENT_LOOP:
        {
          if (!std::isnan(hw_commands_efforts_[i]))
          {
            const double limited_effort = std::clamp(
              hw_commands_efforts_[i], -max_torque_limits_[i], max_torque_limits_[i]);
            const double gear_ratio = std::stod(info_.joints[i].parameters.at("gear_ratio"));
            const double requested_current = limited_effort * 1000 /
              (torque_constants_[i] * gear_ratio);
            const double max_current_milliamps = max_current_limits_[i] * 1000;
            const double current_limit_from_torque =
              max_torque_limits_[i] * 1000 / (torque_constants_[i] * gear_ratio);
            const double limited_current = std::clamp(
              requested_current, -max_current_milliamps,
              std::min(max_current_milliamps, current_limit_from_torque));
            std::int32_t current = static_cast<std::int32_t>(limited_current);
            if (std::abs(current) >= 60000)
            {
              RCLCPP_ERROR(
                rclcpp::get_logger("CubeMarsSystemHardware"),
                "current command is over maximal allowed value of 60000: %d", current);
              return hardware_interface::return_type::ERROR;
            }
            // RCLCPP_INFO(
            //   rclcpp::get_logger("CubeMarsSystemHardware"),
            //   "current command for joint %lu: %d", i, current);

            std::uint8_t data[4];
            data[0] = current >> 24;
            data[1] = current >> 16;
            data[2] = current >> 8;
            data[3] = current;

            if (!send_command(i, can_ids_[i] | (CURRENT_LOOP << 8), data, 4)) {
              return hardware_interface::return_type::ERROR;
            }
          }
          break;
        }
        case SPEED_LOOP:
        {
          if (!std::isnan(hw_commands_velocities_[i]))
          {
            const double limited_velocity = std::clamp(
              hw_commands_velocities_[i], -max_velocity_limits_[i], max_velocity_limits_[i]);
            std::int32_t speed = static_cast<std::int32_t>(
              limited_velocity * erpm_conversions_[i]);
            if (std::abs(speed) >= 100000)
            {
              RCLCPP_ERROR(
                rclcpp::get_logger("CubeMarsSystemHardware"),
                "speed command is over maximal allowed value of 100000: %d", speed);
              return hardware_interface::return_type::ERROR;
            }
            // RCLCPP_INFO(
            //   rclcpp::get_logger("CubeMarsSystemHardware"),
            //   "speed command for joint %lu: %d", i, speed);

            std::uint8_t data[4];
            data[0] = speed >> 24;
            data[1] = speed >> 16;
            data[2] = speed >> 8;
            data[3] = speed;

            if (!send_command(i, can_ids_[i] | (SPEED_LOOP << 8), data, 4)) {
              return hardware_interface::return_type::ERROR;
            }
          }
          break;
        }
        case POSITION_LOOP:
        {
          if (!std::isnan(hw_commands_positions_[i]))
          {
            std::int32_t position = (hw_commands_positions_[i] + enc_offs_[i]) * 10000 * 180 / M_PI;
            if (std::abs(position) >= 360000000)
            {
              RCLCPP_ERROR(
                rclcpp::get_logger("CubeMarsSystemHardware"),
                "speed command is over maximal allowed value of 360000000: %d", position);
              return hardware_interface::return_type::ERROR;
            }
            // RCLCPP_INFO(
            //   rclcpp::get_logger("CubeMarsSystemHardware"),
            //   "position command for joint %lu: %d", i, position);

            std::uint8_t data[4];
            data[0] = position >> 24;
            data[1] = position >> 16;
            data[2] = position >> 8;
            data[3] = position;

            if (!send_command(i, can_ids_[i] | (POSITION_LOOP << 8), data, 4)) {
              return hardware_interface::return_type::ERROR;
            }
          }
          break;
        }
        case POSITION_SPEED_LOOP:
        {
          if (!std::isnan(hw_commands_positions_[i]))
          {
            std::int32_t position = (hw_commands_positions_[i] + enc_offs_[i]) * 10000 * 180 / M_PI;
            const double max_velocity_erpm = max_velocity_limits_[i] * erpm_conversions_[i];
            std::int16_t vel = static_cast<std::int16_t>(
              std::min<double>(limits_[i].first, max_velocity_erpm));
            std::int16_t acc = limits_[i].second;
            if (std::abs(position) >= 360000000)
            {
              RCLCPP_ERROR(
                rclcpp::get_logger("CubeMarsSystemHardware"),
                "position command is over maximal allowed value of 360000000: %d", position);
              return hardware_interface::return_type::ERROR;
            }
            // RCLCPP_INFO(
            //   rclcpp::get_logger("CubeMarsSystemHardware"),
            //   "command for joint %lu: pos %d, vel %d, acc %d",
            //   i, position, vel, acc);

            std::uint8_t data[8];
            data[0] = position >> 24;
            data[1] = position >> 16;
            data[2] = position >> 8;
            data[3] = position;
            data[4] = vel >> 8;
            data[5] = vel;
            data[6] = acc >> 8;
            data[7] = acc;

            if (!send_command(i, can_ids_[i] | (POSITION_SPEED_LOOP << 8), data, 8)) {
              return hardware_interface::return_type::ERROR;
            }
          }
          break;
        }
        }
      }
    }

  return hardware_interface::return_type::OK;
}

}  // namespace cubemars_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  cubemars_hardware::CubeMarsSystemHardware, hardware_interface::SystemInterface)
