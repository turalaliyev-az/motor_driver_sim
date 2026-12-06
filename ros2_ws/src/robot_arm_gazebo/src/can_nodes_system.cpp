// CanNodes — gz-sim sistem plagini: qolun hər oynağında bir virtual sürücü lövhəsi (STM32 firmware-i + motor +
// reduktor + encoderlər, host/node_hw.c), CAN bus-a qoşulu. node_emu ilə eyni koddur; fərq: yük Gazebo-dadır.
//
// Birləşmə (hər fizika addımında, default 0.25 ms):
//   1. CAN bus-dan gələn çərçivələr hər node-un növbəsinə (firmware onları 1 ms-lik tikində oxuyur)
//   2. Gazebo-dan oynağın bucağı və sürəti (yükün, yəni çıxış valının vəziyyəti)
//   3. node_hw 10 µs-lik addımlarla: firmware ISR (20 kHz) + motor + reduktor (boşluq, yay, sönüm). Bu müddətdə
//      çıxış valının bucağı xətti ekstrapolyasiya olunur, reduktorun yükə momenti orta götürülür
//   4. orta moment oynağa qüvvə kimi (JointForceCmd); Gazebo yükü (kütlə, ətalət, qravitasiya, Koriolis,
//      oynaq sürtünməsi) növbəti addımda inteqrallayır.
// Açıq birləşmədir: dayanıqlıq üçün ω·h ≪ 1 (ω = √(k_reduktor / J_yük)). 0.25 ms-də ən sərt hal J6-dır (~0.25).
//
// Sürücü söndürüləndə DC oynaqlarda motor valının tormozu tutur (node_hw: brake): yük reduktorun yayı və
// boşluğu üzərində asılır, qol yıxılmır. Step motorlar söndürüləndə yalnız fiksasiya momenti qalır.
// Tutucu (node 7) daxili modeldir; barmaqlar onun mövqeyinə kinematik qoyulur (T8 vint, 8 mm/dövr).
//
// Həqiqi oynaq vəziyyəti (Gazebo) gz.msgs.Model kimi <truth_topic>-a (250 Hz) yayımlanır: ros_gz_bridge onu
// sensor_msgs/JointState-ə çevirir, can_monitor və RViz həqiqi qolu komanda və ölçülən qolla müqayisə edir.
// Zaman möhürü divar saatıdır (CAN monitoru və RViz də onunla işləyir).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <gz/msgs/model.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

extern "C" {
#include "canif.h"
#include "node_hw.h"
}

namespace robot_arm_gazebo
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kGripperLead = 0.008;  // m / dövr, T8 vint; hər barmaq bu qədər
constexpr double kFingerMax = 0.04;

struct JointCfg
{
  const char * name;
  double i_max;   // A (DC), 0 = default
  double j_load;  // kg·m², firmware-in gücləndirmə əmsalları üçün təxmin (Gazebo-da həqiqi ətalət dəyişir)
  double k_gear;  // Nm/rad
  double c_gear;  // Nm·s/rad
  bool brake;
};

// J1..J6 (NHW_ARM ilə eyni sıra). k_gear: Gazebo-dakı real ətalətlə rezonans ~50..150 Hz olsun;
// c_gear: kontaktın sönümü ζ ≈ 0.1.
const JointCfg kJoints[6] = {
  {"joint_1", 4.0, 0.30, 20000.0, 6.0, true},
  {"joint_2", 8.0, 1.00, 20000.0, 9.0, true},
  {"joint_3", 5.0, 0.40, 20000.0, 6.0, true},
  {"joint_4", 3.0, 0.02, 5000.0, 1.0, true},
  {"joint_5", 0.0, 0.0, 500.0, 0.5, false},
  {"joint_6", 0.0, 0.0, 500.0, 0.5, false},
};
}  // namespace

class CanNodes : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
public:
  ~CanNodes() override
  {
    if (ci_) {
      canif_close(ci_);
    }
  }

  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm)) {
      std::fprintf(stderr, "[CanNodes] plagin modelə qoşulmalıdır\n");
      return;
    }
    const std::string iface = sdf->Get<std::string>("can_interface", "udp").first;
    const bool bl_comp = sdf->Get<bool>("backlash_comp", true).first;
    const bool gripper = sdf->Get<bool>("gripper", true).first;
    truth_topic_ = sdf->Get<std::string>("truth_topic", "/arm/truth/joint_state").first;
    truth_period_ = 1.0 / std::max(1.0, sdf->Get<double>("truth_rate", 250.0).first);

    char err[160];
    ci_ = canif_open(iface.c_str(), err, sizeof err);
    if (!ci_) {
      std::fprintf(stderr, "[CanNodes] CAN interfeysi açılmadı: %s (%s)\n", iface.c_str(), err);
      return;
    }

    n_nodes_ = gripper ? NHW_ARM_N : NHW_ARM_N - 1;
    nodes_.assign(static_cast<size_t>(n_nodes_), nhw_t{});
    for (int i = 0; i < n_nodes_; i++) {
      nhw_t * n = &nodes_[static_cast<size_t>(i)];
      nhw_init(n, i, &NHW_ARM[i], bl_comp, &CanNodes::send_cb, this);
      if (i < 6) {
        const JointCfg & c = kJoints[i];
        double k = c.k_gear, cg = c.c_gear, jl = c.j_load, im = c.i_max;
        // SDF ilə dəyişmək olar: <joint_2><i_max>..</i_max><k_gear>..</k_gear>...</joint_2>
        if (sdf->HasElement(c.name)) {
          auto e = sdf->FindElement(c.name);
          k = e->Get<double>("k_gear", k).first;
          cg = e->Get<double>("c_gear", cg).first;
          jl = e->Get<double>("j_load", jl).first;
          im = e->Get<double>("i_max", im).first;
        }
        if (n->kind == NHW_DC) {
          n->pl.k_gear = k;
          n->pl.c_gear = cg;
          n->pl.JL = jl;  // yalnız firmware-in konfiqurasiyası üçün (plant_step_motor JL istifadə etmir)
          n->brake = c.brake;
        } else {
          n->sp.k_gear = k;
          n->sp.c_gear = cg;
        }
        nhw_reconfigure(n, static_cast<float>(im), bl_comp);
      }
    }
    std::printf(
      "[CanNodes] %d node, CAN: %s (%s), reduktor boşluğunun kompensasiyası: %s, həqiqi vəziyyət: %s\n",
      n_nodes_, iface.c_str(), canif_kind(ci_), bl_comp ? "var" : "yox", truth_topic_.c_str());
    std::fflush(stdout);
    pub_ = gz_node_.Advertise<gz::msgs::Model>(truth_topic_);
    wall0_ = std::chrono::steady_clock::now();
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (!ci_ || info.paused) {
      return;
    }
    if (!resolved_ && !resolve(ecm)) {
      return;
    }
    // 1. CAN
    cp_frame_t f;
    while (canif_recv(ci_, &f, 0) == 1) {
      for (auto & n : nodes_) {
        (void)nhw_rx_push(&n, &f);
      }
    }
    // 2-4. node-lar
    const double dt = std::chrono::duration<double>(info.dt).count();
    sub_acc_ += dt / NHW_DT;
    const int nsub = static_cast<int>(sub_acc_ + 0.5);
    sub_acc_ -= nsub;
    if (nsub <= 0) {
      return;
    }
    for (int j = 0; j < 6 && j < n_nodes_; j++) {
      gz::sim::Joint & jt = joints_[static_cast<size_t>(j)];
      const auto pos = jt.Position(ecm);
      const auto vel = jt.Velocity(ecm);
      const double th0 = (pos && !pos->empty()) ? (*pos)[0] : 0.0;
      const double w0 = (vel && !vel->empty()) ? (*vel)[0] : 0.0;
      nhw_t * n = &nodes_[static_cast<size_t>(j)];
      double tsum = 0.0;
      for (int s = 0; s < nsub; s++) {
        tsum += nhw_phys_step_ext(n, th0 + w0 * (s + 0.5) * NHW_DT, w0);
      }
      torque_[static_cast<size_t>(j)] = tsum / nsub;
      jt.SetForce(ecm, {torque_[static_cast<size_t>(j)]});
    }
    if (n_nodes_ == NHW_ARM_N) {  // tutucu: daxili model, barmaqlar kinematik
      nhw_t * g = &nodes_[NHW_ARM_N - 1];
      for (int s = 0; s < nsub; s++) {
        nhw_phys_step(g);
      }
      finger_ = std::clamp(nhw_out_pos(g) / (2.0 * kPi) * kGripperLead, 0.0, kFingerMax);
      for (auto & fj : fingers_) {
        fj.ResetPosition(ecm, {finger_});
        fj.ResetVelocity(ecm, {0.0});
      }
    }
    sim_t_ += nsub * NHW_DT;
    if (sim_t_ >= next_report_) {
      next_report_ += 10.0;
      report();
    }
  }

  void PostUpdate(const gz::sim::UpdateInfo & info, const gz::sim::EntityComponentManager & ecm) override
  {
    if (!resolved_ || info.paused) {
      return;
    }
    const double t = std::chrono::duration<double>(info.simTime).count();
    if (t < next_truth_) {
      return;
    }
    next_truth_ = t + truth_period_;
    gz::msgs::Model msg;
    msg.set_name("robot_arm");
    const auto wall = std::chrono::system_clock::now().time_since_epoch();
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(wall).count();
    msg.mutable_header()->mutable_stamp()->set_sec(static_cast<int64_t>(ns / 1000000000LL));
    msg.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(ns % 1000000000LL));
    for (size_t j = 0; j < joints_.size(); j++) {
      const auto pos = joints_[j].Position(ecm);
      const auto vel = joints_[j].Velocity(ecm);
      auto * jm = msg.add_joint();
      jm->set_name(kJoints[j].name);
      jm->mutable_axis1()->set_position((pos && !pos->empty()) ? (*pos)[0] : 0.0);
      jm->mutable_axis1()->set_velocity((vel && !vel->empty()) ? (*vel)[0] : 0.0);
      jm->mutable_axis1()->set_force(torque_[j]);
    }
    if (!fingers_.empty()) {
      auto * jm = msg.add_joint();
      jm->set_name("gripper_finger");
      jm->mutable_axis1()->set_position(finger_);
    }
    pub_.Publish(msg);
  }

private:
  static void send_cb(void * user, const cp_frame_t * f)
  {
    auto * self = static_cast<CanNodes *>(user);
    if (canif_send(self->ci_, f) != 0) {
      self->n_tx_err_++;
    }
  }

  bool resolve(gz::sim::EntityComponentManager & ecm)
  {
    joints_.clear();
    for (int j = 0; j < 6 && j < n_nodes_; j++) {
      const gz::sim::Entity e = model_.JointByName(ecm, kJoints[j].name);
      if (e == gz::sim::kNullEntity) {
        return false;  // model hələ tam yaradılmayıb
      }
      gz::sim::Joint jt(e);
      jt.EnablePositionCheck(ecm, true);
      jt.EnableVelocityCheck(ecm, true);
      joints_.push_back(jt);
    }
    fingers_.clear();
    if (n_nodes_ == NHW_ARM_N) {
      for (const char * nm : {"gripper_finger", "gripper_finger_b"}) {
        const gz::sim::Entity e = model_.JointByName(ecm, nm);
        if (e != gz::sim::kNullEntity) {
          fingers_.emplace_back(e);
        }
      }
    }
    torque_.assign(joints_.size(), 0.0);
    resolved_ = true;
    return true;
  }

  void report()
  {
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0_).count();
    std::printf("[CanNodes %6.1f s, RTF %.2f]", sim_t_, wall > 0.0 ? sim_t_ / wall : 0.0);
    for (int j = 0; j < n_nodes_; j++) {
      const nhw_t & n = nodes_[static_cast<size_t>(j)];
      const uint8_t st = nhw_state(&n);
      const char * s = (st & CP_ST_FAULT) ? "FLT" : (st & CP_ST_STREAMING) ? "STR" : (st & CP_ST_ENABLED) ? "EN" :
        "off";
      if (n.kind == NHW_DC) {
        // b̂: öyrənilən boşluq; saxla: ofset çevrilmədi; geri: yoxlama çevirməni geri aldı; səhv: m-in aşkar
        // etdiyi səhv saxlama/çevirmə; f̂ və g: sürtünmə və daimi yük (A); h: öyrənilmiş "saxla" həddi
        // (A, 0 = ehtiyatlı default 1.5·f̂ + keep_margin)
        const bl_t & bl = n.mc.bl;
        std::printf(
          "  J%d %s %.2f° b̂=%.2f° saxla=%u geri=%u səhv=%u/%u f̂=%.2f g=%.2f h=%.2f", j + 1, s,
          nhw_out_pos(&n) * 180.0 / kPi, static_cast<double>(bl.b_est) * 180.0 / kPi, bl.n_keep, bl.n_abort,
          bl.n_wrong_keep, bl.n_wrong_flip, static_cast<double>(bl.fric), static_cast<double>(bl.g_dec),
          static_cast<double>(bl.keep_thr));
      } else {
        std::printf("  J%d %s %.2f°", j + 1, s, nhw_out_pos(&n) * 180.0 / kPi);
      }
    }
    std::printf("\n");
    std::fflush(stdout);
  }

  gz::sim::Model model_{gz::sim::kNullEntity};
  canif_t * ci_{nullptr};
  int n_nodes_{0};
  std::vector<nhw_t> nodes_;
  std::vector<gz::sim::Joint> joints_, fingers_;
  std::vector<double> torque_;
  double finger_{0.0};
  bool resolved_{false};
  double sub_acc_{0.0}, sim_t_{0.0}, next_report_{10.0};
  unsigned long n_tx_err_{0};
  gz::transport::Node gz_node_;
  gz::transport::Node::Publisher pub_;
  std::string truth_topic_;
  double truth_period_{0.004}, next_truth_{0.0};
  std::chrono::steady_clock::time_point wall0_;
};

}  // namespace robot_arm_gazebo

GZ_ADD_PLUGIN(
  robot_arm_gazebo::CanNodes, gz::sim::System, robot_arm_gazebo::CanNodes::ISystemConfigure,
  robot_arm_gazebo::CanNodes::ISystemPreUpdate, robot_arm_gazebo::CanNodes::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(robot_arm_gazebo::CanNodes, "robot_arm_gazebo::CanNodes")
