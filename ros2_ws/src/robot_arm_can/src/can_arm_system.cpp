#include "robot_arm_can/can_arm_system.hpp"

#include <chrono>
#include <cmath>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace robot_arm_can
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Clock = std::chrono::steady_clock;

namespace
{

double now_s()
{
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

std::string state_text(uint8_t s)
{
  std::string t;
  if (s & CP_ST_FAULT) {t += "FAULT ";}
  if (s & CP_ST_TIMEOUT) {t += "TIMEOUT ";}
  if (s & CP_ST_REJECTED) {t += "REJECTED ";}
  return t.empty() ? "?" : t.substr(0, t.size() - 1);
}
}  // namespace

CanArmSystem::~CanArmSystem()
{
  stop_comm();
}

CallbackReturn CanArmSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & hp = info_.hardware_parameters;
  auto param = [&hp](const char * key, const std::string & def) {
      const auto it = hp.find(key);
      return it == hp.end() ? def : it->second;
    };
  try {
    ifname_ = param("can_interface", "udp");
    period_ms_ = std::stoi(param("stream_period_ms", "2"));
    status_div_ = std::stoi(param("status_div", "2"));
    activate_timeout_ms_ = std::stoi(param("activate_timeout_ms", "3000"));
    status_timeout_ms_ = std::stoi(param("status_timeout_ms", "100"));
    extrap_periods_ = std::stoi(param("extrap_periods", "5"));
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "Parametr səhvdir: %s", e.what());
    return CallbackReturn::ERROR;
  }
  if (period_ms_ < 1 || period_ms_ > 25 || status_div_ < 1 || status_div_ > 16 || extrap_periods_ < 1 ||
    extrap_periods_ > 20)
  {
    RCLCPP_FATAL(get_logger(), "stream_period_ms 1..25, status_div 1..16, extrap_periods 1..20 olmalıdır");
    return CallbackReturn::ERROR;
  }

  joints_.clear();
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto & j = info_.joints[i];
    if (j.command_interfaces.size() != 1 ||
      j.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(get_logger(), "%s: yalnız bir 'position' komanda interfeysi olmalıdır", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    bool has_pos = false, has_vel = false;
    for (const auto & s : j.state_interfaces) {
      has_pos |= s.name == hardware_interface::HW_IF_POSITION;
      has_vel |= s.name == hardware_interface::HW_IF_VELOCITY;
    }
    if (!has_pos || !has_vel) {
      RCLCPP_FATAL(get_logger(), "%s: 'position' və 'velocity' vəziyyət interfeysləri lazımdır", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    Joint jj;
    jj.name = j.name;
    jj.pos_if = j.name + "/" + hardware_interface::HW_IF_POSITION;
    jj.vel_if = j.name + "/" + hardware_interface::HW_IF_VELOCITY;
    jj.cmd_if = jj.pos_if;
    const auto it = j.parameters.find("node_id");
    const int id = it == j.parameters.end() ? static_cast<int>(i) + 1 : std::stoi(it->second);
    if (id < 1 || id > static_cast<int>(CM_MAX_JOINTS)) {
      RCLCPP_FATAL(get_logger(), "%s: node_id 1..%u olmalıdır", j.name.c_str(), CM_MAX_JOINTS);
      return CallbackReturn::ERROR;
    }
    jj.node = static_cast<uint8_t>(id);
    // Xətti oynaq (məs. tutucu barmağı, vint ötürməsi): 1 m = neçə cdeg motor valı
    const auto cu = j.parameters.find("cdeg_per_unit");
    if (cu != j.parameters.end()) {
      jj.cdeg_per_unit = std::stod(cu->second);
      if (!(jj.cdeg_per_unit > 0.0)) {
        RCLCPP_FATAL(get_logger(), "%s: cdeg_per_unit müsbət olmalıdır", j.name.c_str());
        return CallbackReturn::ERROR;
      }
    }
    n_nodes_ = std::max<uint8_t>(n_nodes_, jj.node);
    joints_.push_back(jj);
  }
  RCLCPP_INFO(get_logger(), "%zu oynaq, CAN: %s, stream %d ms, STATUS hər %d period, watchdog %d ms",
    joints_.size(), ifname_.c_str(), period_ms_, status_div_, period_ms_ * (1 + extrap_periods_));
  return CallbackReturn::SUCCESS;
}

void CanArmSystem::send_cb(void * user, const cp_frame_t * f)
{
  auto * self = static_cast<CanArmSystem *>(user);  // mtx_ artıq tutulub
  if (canif_send(self->can_, f) != 0) {
    self->n_send_err_++;
  }
}

CallbackReturn CanArmSystem::on_configure(const rclcpp_lifecycle::State &)
{
  char err[160] = {0};
  can_ = canif_open(ifname_.c_str(), err, sizeof err);
  if (can_ == nullptr) {
    RCLCPP_ERROR(get_logger(), "CAN interfeysi '%s' açılmadı: %s", ifname_.c_str(), err);
    if (ifname_.rfind("udp", 0) != 0) {
      RCLCPP_ERROR(get_logger(), "  virtual CAN üçün: tools/can_up.sh vcan0; ya da can_interface:=udp ilə işə salın");
    }
    return CallbackReturn::ERROR;
  }
  cm_init(&cm_, n_nodes_, static_cast<uint8_t>(period_ms_ * 10), &CanArmSystem::send_cb, this);
  run_ = true;
  thread_ = std::thread(&CanArmSystem::comm_loop, this);
  RCLCPP_INFO(get_logger(), "CAN açıldı (%s)", canif_kind(can_));
  return CallbackReturn::SUCCESS;
}

void CanArmSystem::comm_loop()
{
  auto next = Clock::now();
  while (run_) {
    {
      std::lock_guard<std::mutex> lk(mtx_);
      cp_frame_t f;
      while (canif_recv(can_, &f, 0) == 1) {
        cm_rx(&cm_, &f);
      }
      cm_tick_1ms(&cm_);  // ACK gözləyən komandaların təkrarı
    }
    next += std::chrono::milliseconds(1);
    std::this_thread::sleep_until(next);
    if (Clock::now() - next > std::chrono::milliseconds(50)) {
      next = Clock::now();
    }
  }
}

void CanArmSystem::stop_comm()
{
  run_ = false;
  if (thread_.joinable()) {
    thread_.join();
  }
  std::lock_guard<std::mutex> lk(mtx_);
  if (can_ != nullptr) {
    canif_close(can_);
    can_ = nullptr;
  }
}

CallbackReturn CanArmSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_comm();
  return CallbackReturn::SUCCESS;
}

// INFO -> STATUS_DIV -> EXTRAP -> ENABLE; ESP32 master-i və sim/bus_sim.c ilə eyni ardıcıllıq
// (EXTRAP əlavədir: PC master real vaxt deyil, watchdog-a ehtiyat lazımdır).
bool CanArmSystem::bring_up(std::string & why)
{
  const size_t n = joints_.size();
  std::vector<int> stage(n, 0);
  std::vector<uint32_t> last_req(n, 0);
  const auto deadline = Clock::now() + std::chrono::milliseconds(activate_timeout_ms_);
  for (;;) {
    size_t ready = 0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      for (size_t i = 0; i < n; ++i) {
        const uint8_t node = joints_[i].node;
        cm_joint_t * mj = cm_joint(&cm_, node);
        switch (stage[i]) {
          case 0:
            if (mj->present) {
              stage[i] = 1;
            } else if (!cm_busy(&cm_, node) && cm_.ms - last_req[i] >= 20u) {
              const cp_cmd_t c = {CP_CMD_REQ_INFO, 0, 0};
              (void)cm_command(&cm_, node, &c);
              last_req[i] = cm_.ms;
            }
            break;
          case 1:
            if (mj->fault != 0u) {
              why = joints_[i].name + ": node xətadadır (fault " + std::to_string(mj->fault) + ")";
              return false;
            }
            if (cm_param(&cm_, node, true, CP_PAR_STATUS_DIV, status_div_)) {
              stage[i] = 2;
            }
            break;
          case 2:
            if (!cm_busy(&cm_, node)) {
              stage[i] = (mj->last_result == CP_OK) ? 3 : 1;
            }
            break;
          case 3:
            if (cm_param(&cm_, node, true, CP_PAR_EXTRAP, extrap_periods_)) {
              stage[i] = 4;
            }
            break;
          case 4:
            if (!cm_busy(&cm_, node)) {
              if (mj->last_result == CP_OK) {
                stage[i] = 5;
              } else if (mj->last_result == CP_ERR_UNSUPPORTED) {
                // köhnə firmware: default watchdog ilə davam et
                RCLCPP_WARN(get_logger(), "%s: node EXTRAP parametrini tanımır (köhnə firmware), "
                  "watchdog 3 period", joints_[i].name.c_str());
                stage[i] = 5;
              } else {
                stage[i] = 3;
              }
            }
            break;
          case 5: {
              const cp_cmd_t c = {CP_CMD_ENABLE, CP_MODE_POSITION, 0};
              if (cm_command(&cm_, node, &c)) {
                stage[i] = 6;
              }
              break;
            }
          case 6:
            if (!cm_busy(&cm_, node)) {
              stage[i] = (mj->last_result == CP_OK) ? 7 : 5;
            }
            break;
          default:
            ready++;
            break;
        }
      }
    }
    if (ready == n) {
      return true;
    }
    if (Clock::now() > deadline) {
      static const char * kStage[] = {"INFO yoxdur", "STATUS_DIV", "STATUS_DIV cavabı", "EXTRAP", "EXTRAP cavabı",
        "ENABLE", "ENABLE cavabı"};
      std::ostringstream os;
      os << activate_timeout_ms_ << " ms-də hazır olmadı:";
      for (size_t i = 0; i < n; ++i) {
        if (stage[i] < 7) {
          os << " " << joints_[i].name << " (node " << int(joints_[i].node) << ", " << kStage[stage[i]] << ")";
        }
      }
      why = os.str();
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

CallbackReturn CanArmSystem::on_activate(const rclcpp_lifecycle::State &)
{
  std::string why;
  if (!bring_up(why)) {
    RCLCPP_ERROR(get_logger(), "%s", why.c_str());
    RCLCPP_ERROR(get_logger(), "  node-lar işləyirmi (node_emu və ya sürücülər)? Eyni CAN interfeysi (%s)?",
      ifname_.c_str());
    return CallbackReturn::ERROR;
  }
  {
    std::lock_guard<std::mutex> lk(mtx_);
    const double t = now_s();
    for (auto & j : joints_) {
      cm_joint_t * mj = cm_joint(&cm_, j.node);
      j.pos = mj->pos / j.cdeg_per_unit;
      j.cmd = j.pos;
      j.vel = 0.0;
      j.last_n_status = mj->n_status;
      j.act_n_status = mj->n_status;
      j.last_t = t;
      j.last_pos = j.pos;
      mj->target = mj->pos;  // stream sıçrayışsız, cari mövqedən başlayır
      set_state(j.pos_if, j.pos);
      set_state(j.vel_if, 0.0);
      set_command(j.cmd_if, j.pos);
    }
    streaming_ = true;
  }
  RCLCPP_INFO(get_logger(), "%zu node hazırdır (%u ms), stream başladı", joints_.size(), cm_.ms);
  return CallbackReturn::SUCCESS;
}

void CanArmSystem::quick_stop_all()
{
  std::lock_guard<std::mutex> lk(mtx_);
  streaming_ = false;
  if (can_ == nullptr) {
    return;
  }
  for (const auto & j : joints_) {
    const cp_cmd_t c = {CP_CMD_QUICK_STOP, 0, 0};
    (void)cm_command(&cm_, j.node, &c);
  }
}

CallbackReturn CanArmSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  quick_stop_all();
  RCLCPP_INFO(get_logger(), "Stream dayandı, QUICK_STOP göndərildi");
  return CallbackReturn::SUCCESS;
}

CallbackReturn CanArmSystem::on_error(const rclcpp_lifecycle::State &)
{
  quick_stop_all();
  RCLCPP_ERROR(get_logger(), "Xəta: stream dayandırıldı, QUICK_STOP göndərildi");
  return CallbackReturn::SUCCESS;
}

return_type CanArmSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lk(mtx_);
  const double t = now_s();
  for (auto & j : joints_) {
    const cm_joint_t * mj = cm_joint(&cm_, j.node);
    const double pos = mj->pos / j.cdeg_per_unit;
    if (mj->n_status != j.last_n_status) {  // yeni STATUS: sürəti iki ölçmədən hesabla
      const double dt = t - j.last_t;
      if (dt > 1e-4 && dt < 0.1) {
        j.vel = 0.5 * j.vel + 0.5 * (pos - j.last_pos) / dt;
      }
      j.last_n_status = mj->n_status;
      j.last_t = t;
      j.last_pos = pos;
    } else if (t - j.last_t > 0.05) {
      j.vel = 0.0;
    }
    j.pos = pos;
    set_state(j.pos_if, j.pos);
    set_state(j.vel_if, j.vel);

    if (streaming_) {
      if (mj->state & (CP_ST_FAULT | CP_ST_TIMEOUT | CP_ST_REJECTED)) {
        RCLCPP_ERROR(get_logger(), "%s (node %d): %s, fault=%u", j.name.c_str(), j.node,
          state_text(mj->state).c_str(), mj->fault);
        return return_type::ERROR;
      }
      // stream başlayandan sonrakı STATUS-larda node həm aktiv, həm də stream-i izləyən olmalıdır
      const uint8_t need = CP_ST_ENABLED | CP_ST_STREAMING;
      if (mj->n_status != j.act_n_status && (mj->state & need) != need) {
        RCLCPP_ERROR(get_logger(), "%s (node %d): stream-i izləmir (state=0x%02x%s)", j.name.c_str(), j.node,
          mj->state, (mj->state & CP_ST_ENABLED) ? "" : ", söndürülüb");
        return return_type::ERROR;
      }
      if (cm_.ms - mj->last_rx_ms > static_cast<uint32_t>(status_timeout_ms_)) {
        RCLCPP_ERROR(get_logger(), "%s (node %d): %d ms-dir cavab yoxdur", j.name.c_str(), j.node,
          status_timeout_ms_);
        return return_type::ERROR;
      }
    }
  }
  return return_type::OK;
}

return_type CanArmSystem::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  std::lock_guard<std::mutex> lk(mtx_);
  if (!streaming_) {
    return return_type::OK;
  }
  for (auto & j : joints_) {
    const double c = get_command<double>(j.cmd_if);
    if (std::isfinite(c)) {
      j.cmd = c;
    }
    cm_joint(&cm_, j.node)->target = static_cast<int32_t>(std::llround(j.cmd * j.cdeg_per_unit));
  }
  cm_send_stream(&cm_);  // hər dövr bir nöqtə: update_rate = 1000 / stream_period_ms olmalıdır

  const double p_ms = period.seconds() * 1e3;
  if (p_ms > 0.0 && std::fabs(p_ms - period_ms_) > 0.5 * period_ms_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "write() periodu %.2f ms, stream_period_ms %d: controller_manager update_rate uyğun deyil", p_ms,
      period_ms_);
  }
  if (n_send_err_ != 0u) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "CAN göndərmə xətası: %u (bus yoxdur? adapter növbəsi dolu?)",
      n_send_err_);
  }
  return return_type::OK;
}

}  // namespace robot_arm_can

PLUGINLIB_EXPORT_CLASS(robot_arm_can::CanArmSystem, hardware_interface::SystemInterface)
