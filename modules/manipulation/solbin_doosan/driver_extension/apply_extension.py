"""Add a project-owned ROS flange interface to a copied vendor controller.
The original driver tree remains untouched.
"""
from pathlib import Path
import sys

root=Path(sys.argv[1])
cpp=root/'src/dsr_controller2.cpp'
header=root/'include/dsr_controller2/dsr_controller2.hpp'
cmake=root/'CMakeLists.txt'
package=root/'package.xml'

def replace_once(path,old,new):
    text=path.read_text()
    if text.count(old)!=1:
        raise RuntimeError(f'{path}: expected exactly one matching anchor')
    path.write_text(text.replace(old,new,1))

replace_once(cmake,'  dsr_msgs2\n','  dsr_msgs2\n  solbin_interfaces\n')
replace_once(package,'</package>','  <depend>solbin_interfaces</depend>\n</package>')
replace_once(header,'#include "dsr_msgs2/srv/config_create_modbus.hpp"','#include "dsr_msgs2/srv/config_create_modbus.hpp"\n#include "solbin_interfaces/srv/flange_exchange.hpp"')
replace_once(header,'  rclcpp::Service<dsr_msgs2::srv::ConfigCreateModbus>::SharedPtr           m_nh_srv_config_create_modbus;',
'''  rclcpp::Service<dsr_msgs2::srv::ConfigCreateModbus>::SharedPtr           m_nh_srv_config_create_modbus;
  rclcpp::Service<solbin_interfaces::srv::FlangeExchange>::SharedPtr solbin_flange_exchange_;
''')
replace_once(cpp,'    use_rt_topic_pub_ = auto_declare<bool>(PARAM_USE_RT_TOPIC_PUB, false);','    auto_declare<bool>("solbin_allow_gripper_writes", false);\n    use_rt_topic_pub_ = auto_declare<bool>(PARAM_USE_RT_TOPIC_PUB, false);')
replace_once(cpp,'DR_STATE g_stDrState;', '''DR_STATE g_stDrState;
static std::shared_ptr<rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>> solbin_flange_config_pub;
''')
replace_once(cpp,'  m_nh_srv_config_create_modbus   = get_node()->create_service<dsr_msgs2::srv::ConfigCreateModbus>(svc_prefix_ + "modbus/config_create_modbus", config_create_modbus_cb);',
'''  m_nh_srv_config_create_modbus   = get_node()->create_service<dsr_msgs2::srv::ConfigCreateModbus>(svc_prefix_ + "modbus/config_create_modbus", config_create_modbus_cb);
  solbin_flange_config_pub = get_node()->create_publisher<std_msgs::msg::UInt8MultiArray>("solbin/flange_config", 10);
  solbin_flange_exchange_ = get_node()->create_service<solbin_interfaces::srv::FlangeExchange>(
    svc_prefix_ + "solbin/flange_exchange",
    [this](const std::shared_ptr<solbin_interfaces::srv::FlangeExchange::Request> req,
           std::shared_ptr<solbin_interfaces::srv::FlangeExchange::Response> res) {
      // E0509 has X1 only. No port opening/config change is performed.
      const auto & packet = req->packet;
      const bool dxl_read = packet.size() >= 10 && packet.size() <= 64 &&
        packet[0] == 0xff && packet[1] == 0xff && packet[2] == 0xfd &&
        packet[3] == 0 && packet[4] <= 252 && (packet[7] == 1 || packet[7] == 2);
      const bool modbus_read = packet.size() == 8 && packet[0] >= 1 &&
        packet[0] <= 247 && packet[1] == 3 && packet[4] == 0 &&
        packet[5] >= 1 && packet[5] <= 8;
      const uint16_t reg = packet.size() >= 6 ? (packet[2] << 8) | packet[3] : 0;
      const bool modbus_current = packet.size() == 8 && packet[0] >= 1 &&
        packet[0] <= 247 && packet[1] == 6 && reg == 275 &&
        ((packet[4] << 8) | packet[5]) > 0 && ((packet[4] << 8) | packet[5]) <= 1984;
      const bool modbus_profile = packet.size() == 13 && packet[0] >= 1 &&
        packet[0] <= 247 && packet[1] == 16 && (reg == 278 || reg == 280 || reg == 282) &&
        packet[4] == 0 && packet[5] == 2 && packet[6] == 4;
      // Torque Enable is the low byte of Modbus register 256. Only 0/1
      // is allowed; the same explicitly enabled write gate applies.
      const bool modbus_torque = packet.size() == 8 && packet[0] >= 1 &&
        packet[0] <= 247 && packet[1] == 6 && reg == 256 &&
        packet[4] == 0 && (packet[5] == 0 || packet[5] == 1);
      const bool modbus_write = modbus_current || modbus_profile || modbus_torque;
      if (req->port != 1 || (!dxl_read && !modbus_read && !modbus_write)) {
        res->message = "Only unicast read or explicitly enabled gripper profile/position writes";
        return;
      }
      if (modbus_write && !get_node()->get_parameter("solbin_allow_gripper_writes").as_bool()) {
        res->message = "Gripper writes disabled by controller parameter";
        return;
      }
      if (modbus_profile) {
        const uint32_t amount = (static_cast<uint32_t>(packet[9]) << 24) |
          (static_cast<uint32_t>(packet[10]) << 16) | (packet[7] << 8) | packet[8];
        if ((reg == 282 && amount > 1150) || (reg == 280 && (amount == 0 || amount > 2970)) ||
            (reg == 278 && (amount == 0 || amount > 1378788))) {
          res->message = "Gripper position/profile outside manufacturer limits";
          return;
        }
      }
      if (modbus_read || modbus_write) {
        uint16_t crc = 0xffff;
        for (size_t i = 0; i < packet.size() - 2; ++i) {
          crc ^= packet[i];
          for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 1) ? ((crc >> 1) ^ 0xa001) : (crc >> 1);
        }
        if (packet[packet.size()-2] != (crc & 0xff) || packet.back() != (crc >> 8)) {
          res->message = "Invalid Modbus request CRC";
          return;
        }
      }
      if (g_bIsEmulatorMode || !Drfl || Drfl->get_robot_state() != STATE_STANDBY) {
        res->message = "Physical robot must be in standby";
        return;
      }
      // The supplied Humble fork opens/closes legacy flange ports explicitly.
      // New configurable flanges use their existing port settings instead.
      if (req->legacy_open) {
        if (req->baudrate != 57600 && req->baudrate != 115200 && req->baudrate != 9600) {
          res->message = "Unverified legacy flange baud rate";
          return;
        }
        if (!Drfl->flange_serial_open(1, req->baudrate, BYTE_SIZE_EIGHTBITS,
              PARITY_CHECK_NONE, STOPBITS_ONE)) {
          res->message = "Legacy flange serial open rejected";
          return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
      }
      std::vector<char> bytes(packet.begin(), packet.end());
      if (!Drfl->flange_serial_write(static_cast<int>(bytes.size()), bytes.data(), 1)) {
        if (req->legacy_open) Drfl->flange_serial_close(1);
        res->message = "Flange transmission rejected";
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      auto reply = Drfl->flange_serial_read(3.0f, 1);
      if (!reply || reply->_iSize <= 0 || reply->_iSize > 256) {
        if (req->legacy_open) Drfl->flange_serial_close(1);
        res->message = "Flange response timeout";
        return;
      }
      res->reply.assign(reply->_cRxd, reply->_cRxd + reply->_iSize);
      if (req->legacy_open) Drfl->flange_serial_close(1);
      res->success = true;
    });''')
replace_once(cpp,'void OnMonitoringDataExCB(const LPMONITORING_DATA_EX pData)\n{',
'''void OnMonitoringDataExCB(const LPMONITORING_DATA_EX pData)
{
    if (pData && solbin_flange_config_pub) {
        const auto & cfg = pData->_tFlangeIo._tConfig;
        std_msgs::msg::UInt8MultiArray msg;
        msg.data = {cfg._iX1Rs485FAIPinMux, cfg._iVoutLevel,
                    cfg._szX1DataLength, cfg._szX1Parity, cfg._szX1StopBit};
        msg.data.insert(msg.data.end(), cfg._szX1Baudrate, cfg._szX1Baudrate + 7);
        solbin_flange_config_pub->publish(msg);
    }''')

# The controller's real-time write takes about 23 ms on the E0509. Set a
# 33 ms cycle consistently for both the controller manager and hardware URDF.
replace_once(root/'config/dsr_controller2.yaml','update_rate: 100  # Hz','update_rate: 30  # Hz')

# The trajectory controller consumes rolling Servo trajectories while a key is held.
replace_once(root/'config/dsr_controller2.yaml',"  dsr_moveit_controller:\n    ros__parameters:\n      command_interfaces:","  dsr_moveit_controller:\n    ros__parameters:\n      allow_nonzero_velocity_at_trajectory_end: true\n      interpolate_from_desired_state: true\n      set_last_command_interface_value_as_state_on_activation: false\n      cmd_timeout: 0.2\n      command_interfaces:")
