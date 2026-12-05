// ros2_control aparat interfeysi: robot qolunun oynaqları bizim CAN protokolu ilə.
//
// Master tərəfinin protokol kodu (firmware/can/can_master.c) dəyişmədən istifadə olunur:
// ESP32-də işləyəcək eyni C kodu burada PC-də işləyir.
//
//   on_configure : CAN interfeysini açır, 1 kHz rabitə axınını başladır (qəbul + təkrar göndərmə)
//   on_activate  : INFO -> STATUS_DIV -> ENABLE, sonra stream cari mövqedən başlayır
//   write()      : hər controller_manager dövründə (500 Hz) bir STREAM nöqtəsi
//   read()       : STATUS-dan mövqe və sürət; FAULT / TIMEOUT / REJECTED / susan node -> ERROR
//   on_deactivate: stream dayanır, hər node-a QUICK_STOP
#ifndef ROBOT_ARM_CAN__CAN_ARM_SYSTEM_HPP_
#define ROBOT_ARM_CAN__CAN_ARM_SYSTEM_HPP_

#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "rclcpp_lifecycle/state.hpp"

extern "C" {
#include "can_master.h"
#include "canif.h"
}

namespace robot_arm_can
{

class CanArmSystem : public hardware_interface::SystemInterface
{
public:
  ~CanArmSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & prev) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & prev) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & prev) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & prev) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & prev) override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Joint
  {
    std::string name, pos_if, vel_if, cmd_if;
    uint8_t node = 0;
    double pos = 0.0, vel = 0.0, cmd = 0.0;  // rad, rad/s (xətti oynaq: m, m/s)
    double cdeg_per_unit = 18000.0 / M_PI;   // ROS vahidi -> protokol vahidi (0.01° motor valı)
    uint32_t last_n_status = 0;
    uint32_t act_n_status = 0;  // aktivləşmə anındakı STATUS sayı
    double last_t = 0.0, last_pos = 0.0;
  };

  static void send_cb(void * user, const cp_frame_t * f);
  void comm_loop();
  void stop_comm();
  bool bring_up(std::string & why);
  void quick_stop_all();

  std::vector<Joint> joints_;
  std::string ifname_ = "udp";
  int period_ms_ = 2;
  int status_div_ = 2;
  int activate_timeout_ms_ = 3000;
  int status_timeout_ms_ = 100;
  int extrap_periods_ = 5;  // node stream itəndə neçə period ekstrapolyasiya edir (watchdog = 1 + bu)

  canif_t * can_ = nullptr;
  cm_master_t cm_{};
  uint8_t n_nodes_ = 0;
  std::mutex mtx_;  // cm_ və can_ yalnız bununla
  std::thread thread_;
  std::atomic<bool> run_{false};
  bool streaming_ = false;
  uint32_t n_send_err_ = 0;
};

}  // namespace robot_arm_can

#endif  // ROBOT_ARM_CAN__CAN_ARM_SYSTEM_HPP_
