// can_monitor — CAN bus-ı passiv dinləyir (heç nə göndərmir) və RViz üçün nəşr edir.
//
//   STREAM (master -> node-lar):  /cmd/joint_states   — master-in komandası (şəffaf "kölgə" qol)
//   STATUS (node-lar -> master):  /joint_states       — node-ların ölçdüyü mövqe (publish_measured)
//   /truth/joint_states (Gazebo): qolun həqiqi vəziyyəti (fizika), müqayisə üçün
//   /arm_viz/markers:             alət ucunun yolları: komanda (boz), həqiqi (mavi), ölçülən (yaşıl),
//                                 həqiqi yolun ideal yoldan meyli böyüdülmüş (narıncı), canlı rəqəmlər
//   /arm_viz/tcp_error:           [yoldan meyl, mm; izləmə xətası, mm; maks meyl, mm; dayanma xətası, mm]
//
// Alət ucu firmware/kin (Lie qrupları, master-in özünün kodu) ilə hesablanır. Master ROS-suz
// (master_demo -c) və ya ROS 2 (ros2_control + MoveIt) ola bilər: monitor üçün fərq yoxdur.
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

extern "C" {
#include "arm_model.h"
#include "canif.h"
#include "canproto.h"
#include "kin.h"
}

namespace {

constexpr int kArm = 6;
constexpr int kNodes = 7;  // + tutucu
constexpr double kCdegToRad = M_PI / 18000.0;
constexpr double kGripCdegPerM = 4500000.0;  // robot_arm.ros2_control.xacro: cdeg_per_unit

using Clock = std::chrono::steady_clock;
using Vec3 = std::array<double, 3>;

double dist(const Vec3 &a, const Vec3 &b)
{
  return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}

// p-dən [a, b] parçasına ən qısa məsafə; t — parçadakı ən yaxın nöqtənin parametri
double seg_dist(const Vec3 &p, const Vec3 &a, const Vec3 &b, double *t_out)
{
  Vec3 ab{b[0] - a[0], b[1] - a[1], b[2] - a[2]}, ap{p[0] - a[0], p[1] - a[1], p[2] - a[2]};
  const double L2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
  double t = L2 > 0 ? (ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / L2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  *t_out = t;
  return dist(p, Vec3{a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]});
}

Vec3 tcp(const double q[kArm])
{
  float qf[kArm];
  for (int j = 0; j < kArm; j++) {
    qf[j] = static_cast<float>(q[j]);
  }
  lie_se3_t T;
  kin_fk(&kin_arm_model, qf, &T);
  return {T.p[0], T.p[1], T.p[2]};
}

struct Stamped {
  double t;  // s, monitorun saatı ilə
  Vec3 p;
};

}  // namespace

class CanMonitor : public rclcpp::Node
{
public:
  CanMonitor() : Node("can_monitor")
  {
    iface_ = declare_parameter<std::string>("can_interface", "udp");
    publish_measured_ = declare_parameter<bool>("publish_measured", true);
    delay_ = declare_parameter<double>("delay_ms", 6.0) * 1e-3;
    magnify_ = declare_parameter<double>("magnify", 20.0);
    trail_max_ = static_cast<size_t>(declare_parameter<int>("trail_points", 40000));
    frame_ = declare_parameter<std::string>("frame_id", "world");

    char err[160];
    ci_ = canif_open(iface_.c_str(), err, sizeof err);
    if (ci_ == nullptr) {
      throw std::runtime_error(std::string("CAN interfeysi açılmadı: ") + err);
    }
    t0_ = Clock::now();

    pub_cmd_ = create_publisher<sensor_msgs::msg::JointState>("/cmd/joint_states", 10);
    if (publish_measured_) {
      pub_meas_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    }
    pub_mk_ = create_publisher<visualization_msgs::msg::MarkerArray>("/arm_viz/markers", 10);
    pub_err_ = create_publisher<std_msgs::msg::Float64MultiArray>("/arm_viz/tcp_error", 10);
    sub_truth_ = create_subscription<sensor_msgs::msg::JointState>(
      "/truth/joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) { on_truth(*m); });
    timer_ = create_wall_timer(std::chrono::milliseconds(33), [this] { publish(); });
    rx_thread_ = std::thread([this] { rx_loop(); });
    RCLCPP_INFO(get_logger(), "CAN bus dinlənilir (%s, %s), heç nə göndərilmir", iface_.c_str(), canif_kind(ci_));
  }

  ~CanMonitor() override
  {
    stop_ = true;
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
    canif_close(ci_);
  }

private:
  double now_s() const { return std::chrono::duration<double>(Clock::now() - t0_).count(); }

  // ---------------- CAN ----------------
  void rx_loop()
  {
    cp_frame_t f;
    while (!stop_) {
      if (canif_recv(ci_, &f, 20000) != 1) {
        continue;
      }
      std::lock_guard<std::mutex> lk(mu_);
      const uint8_t fn = CP_ID_FUNC(f.id), node = CP_ID_NODE(f.id);
      if (fn == CP_FUNC_STREAM) {
        cp_stream_t s;
        if (!cp_dec_stream(&f, &s)) {
          continue;
        }
        for (unsigned k = 0; k < CP_STREAM_SLOTS; k++) {
          const int n = node * CP_STREAM_SLOTS + static_cast<int>(k);  // 0-dan
          if (n < kNodes) {
            cmd_[n] = cp_unwrap16(cmd_[n], s.pos[k]);
            cmd_ok_[n] = true;
          }
        }
        if (node == 0) {
          on_stream_tick();
        }
      } else if (fn == CP_FUNC_STATUS && node >= 1 && node <= kNodes) {
        cp_status_t s;
        if (cp_dec_status(&f, &s)) {
          meas_[node - 1] = cp_unwrap16(meas_[node - 1], s.pos);
          meas_ok_[node - 1] = true;
        }
      } else if (fn == CP_FUNC_INFO && node >= 1 && node <= kNodes) {
        cp_info_t i;
        if (cp_dec_info(&f, &i)) {  // tam (sarılmamış) mövqe: açma üçün istinad
          meas_[node - 1] = i.pos;
          if (!cmd_ok_[node - 1]) {
            cmd_[node - 1] = i.pos;
          }
        }
      }
    }
  }

  // hər STREAM periodunda (qrup 0 çərçivəsi): komandanın alət ucu
  void on_stream_tick()
  {
    for (int j = 0; j < kArm; j++) {
      if (!cmd_ok_[j]) {
        return;
      }
    }
    const double t = now_s();
    if (t - last_stream_ > 1.0) {  // yeni proqram: izləri və statistikanı sıfırla
      reset_stats();
    }
    last_stream_ = t;
    double q[kArm];
    for (int j = 0; j < kArm; j++) {
      q[j] = cmd_[j] * kCdegToRad;
    }
    const Vec3 p = tcp(q);
    cmd_hist_.push_back({t, p});
    while (!cmd_hist_.empty() && cmd_hist_.front().t < t - 4.0) {
      cmd_hist_.pop_front();
    }
    moving_ = cmd_hist_.size() > 10 && dist(p, cmd_hist_[cmd_hist_.size() - 11].p) > 2e-5;  // > 1 mm/s
    if (moving_) {
      still_since_ = t;
    }
    push_trail(trail_cmd_, p, 2e-4);
  }

  void reset_stats()
  {
    trail_cmd_.clear();
    trail_truth_.clear();
    trail_meas_.clear();
    trail_mag_.clear();
    cmd_hist_.clear();
    max_path_ = max_hold_ = 0.0;
    sum_trk2_ = 0.0;
    n_trk_ = 0;
  }

  void push_trail(std::vector<Vec3> &tr, const Vec3 &p, double min_step)
  {
    if (tr.empty() || dist(tr.back(), p) >= min_step) {
      if (tr.size() >= trail_max_) {
        tr.erase(tr.begin(), tr.begin() + static_cast<long>(trail_max_ / 10));
      }
      tr.push_back(p);
    }
  }

  // komandanın t anındakı alət ucu (xətti interpolyasiya)
  bool cmd_at(double t, Vec3 *p) const
  {
    if (cmd_hist_.size() < 2 || t < cmd_hist_.front().t) {
      return false;
    }
    for (size_t i = cmd_hist_.size() - 1; i > 0; i--) {
      if (cmd_hist_[i - 1].t <= t) {
        const auto &a = cmd_hist_[i - 1], &b = cmd_hist_[i];
        const double u = b.t > a.t ? std::clamp((t - a.t) / (b.t - a.t), 0.0, 1.0) : 1.0;
        *p = {a.p[0] + u * (b.p[0] - a.p[0]), a.p[1] + u * (b.p[1] - a.p[1]), a.p[2] + u * (b.p[2] - a.p[2])};
        return true;
      }
    }
    return false;
  }

  // ---------------- Gazebo: həqiqi vəziyyət ----------------
  void on_truth(const sensor_msgs::msg::JointState &m)
  {
    double q[kArm];
    int found = 0;
    for (size_t i = 0; i < m.name.size() && i < m.position.size(); i++) {
      const auto &nm = m.name[i];
      if (nm.size() == 7 && nm.rfind("joint_", 0) == 0) {
        const int j = nm[6] - '1';
        if (j >= 0 && j < kArm) {
          q[j] = m.position[i];
          found |= 1 << j;
        }
      }
    }
    if (found != (1 << kArm) - 1) {
      return;
    }
    const Vec3 p = tcp(q);
    std::lock_guard<std::mutex> lk(mu_);
    const double t = now_s();
    truth_p_ = p;
    truth_ok_ = true;
    if (cmd_hist_.size() < 2 || t - last_stream_ > 0.5) {
      return;
    }
    push_trail(trail_truth_, p, 2e-4);
    // ideal yoldan meyl: son 3 s-in komanda yoluna (polilin) ən qısa məsafə
    double best = 1e9, bt = 0.0;
    size_t bi = 0;
    for (size_t i = 1; i < cmd_hist_.size(); i++) {
      if (cmd_hist_[i].t < t - 3.0) {
        continue;
      }
      double u;
      const double d = seg_dist(p, cmd_hist_[i - 1].p, cmd_hist_[i].p, &u);
      if (d < best) {
        best = d;
        bi = i;
        bt = u;
      }
    }
    if (best < 1e8) {
      path_ = best;
      const Vec3 &a = cmd_hist_[bi - 1].p, &b = cmd_hist_[bi].p;
      const Vec3 near{a[0] + bt * (b[0] - a[0]), a[1] + bt * (b[1] - a[1]), a[2] + bt * (b[2] - a[2])};
      push_trail(trail_mag_,
                 Vec3{near[0] + magnify_ * (p[0] - near[0]), near[1] + magnify_ * (p[1] - near[1]),
                      near[2] + magnify_ * (p[2] - near[2])},
                 2e-4);
    }
    Vec3 pc;
    if (cmd_at(t - delay_, &pc)) {
      trk_ = dist(p, pc);
      if (moving_) {
        max_path_ = std::max(max_path_, path_);
        sum_trk2_ += trk_ * trk_;
        n_trk_++;
      } else if (t - still_since_ > 0.3) {
        hold_ = dist(p, cmd_hist_.back().p);
        max_hold_ = std::max(max_hold_, hold_);
      }
    }
  }

  // ---------------- nəşr ----------------
  sensor_msgs::msg::JointState joints(const int32_t *cdeg, const bool *ok) const
  {
    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    for (int j = 0; j < kArm; j++) {
      js.name.push_back("joint_" + std::to_string(j + 1));
      js.position.push_back(ok[j] ? cdeg[j] * kCdegToRad : 0.0);
    }
    js.name.push_back("gripper_finger");
    js.position.push_back(ok[6] ? cdeg[6] / kGripCdegPerM : 0.0);
    return js;
  }

  visualization_msgs::msg::Marker line(int id, const std::vector<Vec3> &pts, float r, float g, float b, float a,
                                       double w) const
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_;
    m.header.stamp = now();
    m.ns = "tcp";
    m.id = id;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = pts.size() >= 2 ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
    m.pose.orientation.w = 1.0;
    m.scale.x = w;
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = a;
    for (const auto &p : pts) {
      geometry_msgs::msg::Point q;
      q.x = p[0];
      q.y = p[1];
      q.z = p[2];
      m.points.push_back(q);
    }
    return m;
  }

  void publish()
  {
    std::lock_guard<std::mutex> lk(mu_);
    bool any = false;
    for (int j = 0; j < kArm; j++) {
      any |= cmd_ok_[j];
    }
    if (any) {
      pub_cmd_->publish(joints(cmd_, cmd_ok_));
    }
    if (pub_meas_) {
      bool mok = false;
      for (int j = 0; j < kArm; j++) {
        mok |= meas_ok_[j];
      }
      if (mok) {
        auto js = joints(meas_, meas_ok_);
        pub_meas_->publish(js);
        double q[kArm];
        for (int j = 0; j < kArm; j++) {
          q[j] = js.position[static_cast<size_t>(j)];
        }
        if (now_s() - last_stream_ < 0.5) {
          push_trail(trail_meas_, tcp(q), 2e-4);
        }
      }
    }

    visualization_msgs::msg::MarkerArray ma;
    ma.markers.push_back(line(0, trail_cmd_, 0.55f, 0.58f, 0.62f, 1.0f, 0.0025));
    ma.markers.push_back(line(1, trail_truth_, 0.04f, 0.36f, 1.0f, 1.0f, 0.0018));
    ma.markers.push_back(line(2, trail_meas_, 0.0f, 0.63f, 0.35f, 0.8f, 0.0012));
    ma.markers.push_back(line(3, trail_mag_, 1.0f, 0.55f, 0.0f, 1.0f, 0.0018));

    visualization_msgs::msg::Marker tip;
    tip.header.frame_id = frame_;
    tip.header.stamp = now();
    tip.ns = "tcp";
    tip.id = 4;
    tip.type = visualization_msgs::msg::Marker::SPHERE;
    tip.action = truth_ok_ ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
    tip.pose.position.x = truth_p_[0];
    tip.pose.position.y = truth_p_[1];
    tip.pose.position.z = truth_p_[2];
    tip.pose.orientation.w = 1.0;
    tip.scale.x = tip.scale.y = tip.scale.z = 0.012;
    tip.color.r = 0.9f;
    tip.color.g = 0.15f;
    tip.color.b = 0.12f;
    tip.color.a = 1.0f;
    ma.markers.push_back(tip);

    const double rms = n_trk_ ? std::sqrt(sum_trk2_ / static_cast<double>(n_trk_)) : 0.0;
    char txt[512];
    if (truth_ok_) {
      std::snprintf(txt, sizeof txt,
                    "Alət ucu (Gazebo, həqiqi):\n"
                    "ideal yoldan: %.3f mm   (maks %.3f mm)\n"
                    "komandadan, %.0f ms gecikmə çıxılıb: %.3f mm (rms %.3f mm)\n"
                    "dayanmada: %.3f mm (maks %.3f mm)\n"
                    "narıncı iz: meyl %.0fx böyüdülüb",
                    path_ * 1e3, max_path_ * 1e3, delay_ * 1e3, trk_ * 1e3, rms * 1e3, hold_ * 1e3, max_hold_ * 1e3,
                    magnify_);
    } else {
      std::snprintf(txt, sizeof txt, "Gazebo-dan /truth/joint_states gözlənilir…\nkomanda: %s", any ? "var" : "yoxdur");
    }
    visualization_msgs::msg::Marker tx;
    tx.header.frame_id = frame_;
    tx.header.stamp = now();
    tx.ns = "text";
    tx.id = 5;
    tx.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    tx.action = visualization_msgs::msg::Marker::ADD;
    tx.pose.position.x = 0.35;
    tx.pose.position.y = 0.0;
    tx.pose.position.z = 1.05;
    tx.pose.orientation.w = 1.0;
    tx.scale.z = 0.035;
    tx.color.r = tx.color.g = tx.color.b = 0.1f;
    tx.color.a = 1.0f;
    tx.text = txt;
    ma.markers.push_back(tx);
    pub_mk_->publish(ma);

    std_msgs::msg::Float64MultiArray e;
    e.data = {path_ * 1e3, trk_ * 1e3, max_path_ * 1e3, hold_ * 1e3};
    pub_err_->publish(e);
  }

  std::string iface_, frame_;
  bool publish_measured_{true};
  double delay_{0.006}, magnify_{20.0};
  size_t trail_max_{40000};
  canif_t *ci_{nullptr};
  Clock::time_point t0_;

  std::mutex mu_;
  int32_t cmd_[kNodes]{}, meas_[kNodes]{};
  bool cmd_ok_[kNodes]{}, meas_ok_[kNodes]{};
  std::deque<Stamped> cmd_hist_;
  std::vector<Vec3> trail_cmd_, trail_truth_, trail_meas_, trail_mag_;
  Vec3 truth_p_{};
  bool truth_ok_{false}, moving_{false};
  double last_stream_{-10.0}, still_since_{0.0};
  double path_{0}, trk_{0}, hold_{0}, max_path_{0}, max_hold_{0}, sum_trk2_{0};
  long n_trk_{0};

  std::atomic<bool> stop_{false};
  std::thread rx_thread_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_cmd_, pub_meas_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_mk_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_err_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_truth_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CanMonitor>());
  rclcpp::shutdown();
  return 0;
}
