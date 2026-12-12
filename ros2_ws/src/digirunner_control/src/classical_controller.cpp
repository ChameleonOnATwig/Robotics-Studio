// Copyright 2026 Digi-Runner team. MIT License.
//
// classical_controller (#15, #16): the hand-written controller in the controller slot.
//   in:     joint_states (sensor_msgs/JointState, rad, matched by joint name)
//           imu/data     (sensor_msgs/Imu: fall detection, and balance if the gains are set)
//   out:    joint_commands (std_msgs/Float64MultiArray, rad, in `joints` order), 50 Hz
//           robot_mode     (std_msgs/String): waiting, standing_up, standing, walking,
//                          returning, fallen
//   action: walk (digirunner_interfaces/action/Walk): walk `steps` steps, with current_step
//           feedback. Cancel = ease back to standing.
//   fall (#16): pitch or roll past fall.tilt_limit_deg for fall.hold_time aborts the walk,
//           stops all commands and calls servos/set_torque(false). It stays limp until a
//           person calls ~/reset (std_srvs/Trigger), which turns torque on and stands up again.
// Subscription callbacks only store the latest message; one timer does all the work and
// nothing blocks. It never commands a jump: it starts from the measured pose, eases between
// poses, and limits every joint to max_speed.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "digirunner_control/gait.hpp"
#include "digirunner_interfaces/action/walk.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace digirunner_control
{

using Walk = digirunner_interfaces::action::Walk;
using GoalHandle = rclcpp_action::ServerGoalHandle<Walk>;
using SetBool = std_srvs::srv::SetBool;
using Trigger = std_srvs::srv::Trigger;
using Clock = std::chrono::steady_clock;
enum class Mode {kWaiting, kStandingUp, kStanding, kWalking, kReturning, kFallen};

static const char * mode_name(Mode m)
{
  switch (m) {
    case Mode::kWaiting: return "waiting";
    case Mode::kStandingUp: return "standing_up";
    case Mode::kStanding: return "standing";
    case Mode::kWalking: return "walking";
    case Mode::kReturning: return "returning";
    default: return "fallen";
  }
}

class ClassicalController : public rclcpp::Node
{
public:
  ClassicalController()
  : Node("classical_controller")
  {
    // URDF joint names (digirunner_description) and axis signs: see gait_params.yaml.
    names_ = declare_parameter<std::vector<std::string>>(
      "joints", {"left_hip_yaw_joint", "left_hip_pitch_joint", "left_knee_joint",
        "right_hip_yaw_joint", "right_hip_pitch_joint", "right_knee_joint"});
    stand_ = six("stand_pose", 0.0);
    const auto dir = declare_parameter<std::vector<double>>(
      "gait_direction", {1.0, -1.0, 1.0, 1.0, -1.0, 1.0});
    if (dir.size() != 6) {throw std::invalid_argument("gait_direction must have 6 values");}
    std::copy(dir.begin(), dir.end(), dir_.begin());
    const double rate_hz = declare_parameter<double>("rate_hz", 50.0);
    stand_up_time_ = declare_parameter<double>("stand_up_time", 2.0);
    return_time_ = declare_parameter<double>("return_time", 1.5);
    max_speed_ = declare_parameter<double>("max_speed", 2.0);
    ramp_cycles_ = declare_parameter<double>("ramp_cycles", 1.0);
    state_timeout_ = declare_parameter<double>("joint_states_timeout", 0.5);
    gait_.frequency = declare_parameter<double>("gait.frequency", gait_.frequency);
    gait_.swing = declare_parameter<double>("gait.swing", gait_.swing);
    gait_.lift_hip = declare_parameter<double>("gait.lift_hip", gait_.lift_hip);
    gait_.lift_calf = declare_parameter<double>("gait.lift_calf", gait_.lift_calf);
    gait_.lift_phase = declare_parameter<double>("gait.lift_phase", gait_.lift_phase);
    gait_.lift_power = declare_parameter<double>("gait.lift_power", gait_.lift_power);
    gait_.sway = declare_parameter<double>("gait.sway", gait_.sway);
    gait_.sway_phase = declare_parameter<double>("gait.sway_phase", gait_.sway_phase);
    kp_ = declare_parameter<double>("balance.kp", 0.0);
    kd_ = declare_parameter<double>("balance.kd", 0.0);
    tilt_limit_ = declare_parameter<double>("fall.tilt_limit_deg", 30.0) * kPi / 180.0;
    hold_time_ = declare_parameter<double>("fall.hold_time", 0.1);
    require_imu_ = declare_parameter<bool>("fall.require_imu", true);
    imu_timeout_ = declare_parameter<double>("imu_timeout", 0.2);

    if (names_.size() != 6 || std::set<std::string>(names_.begin(), names_.end()).size() != 6) {
      throw std::invalid_argument("joints must list 6 different joint names");
    }
    if (rate_hz <= 0 || max_speed_ <= 0 || gait_.frequency <= 0 || ramp_cycles_ < 0 ||
      gait_.lift_power <= 0 || state_timeout_ <= 0 || tilt_limit_ <= 0 || hold_time_ < 0 ||
      imu_timeout_ <= 0)
    {
      throw std::invalid_argument(
              "need rate_hz, max_speed, gait.frequency, gait.lift_power, joint_states_timeout, "
              "fall.tilt_limit_deg and imu_timeout > 0, and ramp_cycles, fall.hold_time >= 0");
    }
    dt_ = 1.0 / rate_hz;

    state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10, [this](const sensor_msgs::msg::JointState & m) {on_state(m);});
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu/data", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::Imu & m) {
        imu_ = m;
        imu_time_ = Clock::now();
      });
    cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "joint_commands", rclcpp::QoS(1).reliable());
    mode_pub_ = create_publisher<std_msgs::msg::String>(
      "robot_mode", rclcpp::QoS(1).reliable().transient_local());
    walk_server_ = rclcpp_action::create_server<Walk>(
      this, "walk",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Walk::Goal> g) {
        return on_goal(*g);
      },
      [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<GoalHandle> g) {on_accepted(g);});
    torque_ = create_client<SetBool>("servos/set_torque");
    reset_srv_ = create_service<Trigger>(
      "~/reset", [this](const std::shared_ptr<Trigger::Request>,
      std::shared_ptr<Trigger::Response> res) {on_reset(*res);});
    timer_ = create_wall_timer(std::chrono::duration<double>(dt_), [this] {tick();});
    publish_mode();
    RCLCPP_INFO(get_logger(), "waiting for joint_states (%s, ...)", names_[0].c_str());
  }

  ~ClassicalController() override
  {
    if (goal_) {goal_->abort(result());}
  }

private:
  Joints six(const std::string & name, double fill)
  {
    const auto v = declare_parameter<std::vector<double>>(name, std::vector<double>(6, fill));
    if (v.size() != 6) {throw std::invalid_argument(name + " must have 6 values");}
    Joints j{};
    std::copy(v.begin(), v.end(), j.begin());
    return j;
  }

  double since(Clock::time_point t) const
  {
    return std::chrono::duration<double>(Clock::now() - t).count();
  }

  // ---- callbacks: store only ----
  void on_state(const sensor_msgs::msg::JointState & m)
  {
    Joints q{};
    for (std::size_t i = 0; i < names_.size(); ++i) {
      const auto it = std::find(m.name.begin(), m.name.end(), names_[i]);
      const auto k = static_cast<std::size_t>(it - m.name.begin());
      if (it == m.name.end() || k >= m.position.size() || !std::isfinite(m.position[k])) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "joint_states has no usable '%s'", names_[i].c_str());
        return;
      }
      q[i] = m.position[k];
    }
    measured_ = q;
    state_time_ = Clock::now();
  }

  rclcpp_action::GoalResponse on_goal(const Walk::Goal & g)
  {
    const char * why = nullptr;
    if (g.steps < 1) {
      why = "steps must be at least 1";
    } else if (mode_ != Mode::kStanding || goal_) {
      why = "not standing still yet";
    } else if (!state_fresh()) {
      why = "no recent joint_states";
    } else if (require_imu_ && !tilt()) {
      why = "no recent imu/data (fall detection needs it, or set fall.require_imu: false)";
    }
    if (why) {
      RCLCPP_WARN(get_logger(), "walk goal rejected: %s", why);
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void on_accepted(std::shared_ptr<GoalHandle> g)
  {
    goal_ = g;
    goal_steps_ = g->get_goal()->steps;
    feedback_step_ = 0;
    enter(Mode::kWalking);
    RCLCPP_INFO(get_logger(), "walking %d steps", goal_steps_);
  }

  // ---- the 50 Hz loop ----
  bool state_fresh() const {return measured_ && since(state_time_) < state_timeout_;}

  // {roll, pitch} in rad from a recent imu/data, or nothing if the IMU is silent.
  std::optional<std::pair<double, double>> tilt() const
  {
    if (!imu_ || since(imu_time_) > imu_timeout_) {return std::nullopt;}
    const auto & q = imu_->orientation;
    return std::make_pair(
      std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
      std::asin(std::clamp(2 * (q.w * q.y - q.z * q.x), -1.0, 1.0)));
  }

  bool tilted(const std::pair<double, double> & t) const
  {
    return std::abs(t.first) > tilt_limit_ || std::abs(t.second) > tilt_limit_;
  }

  // #16: true (and the robot is now limp) if it has been tilted past the limit for hold_time.
  bool check_fall()
  {
    const auto t = tilt();
    if (!t || !tilted(*t)) {
      over_since_.reset();
      return false;
    }
    if (!over_since_) {over_since_ = Clock::now();}
    if (since(*over_since_) < hold_time_) {return false;}
    RCLCPP_ERROR(
      get_logger(), "FALL: pitch %.1f deg, roll %.1f deg (limit %.0f): stopping and going limp",
      t->second * 180 / kPi, t->first * 180 / kPi, tilt_limit_ * 180 / kPi);
    if (goal_) {
      goal_->abort(result());
      goal_.reset();
    }
    over_since_.reset();
    torque_off_sent_ = false;
    enter(Mode::kFallen);
    fallen_tick();
    return true;
  }

  // While fallen: no joint_commands, and make sure servos/set_torque(false) gets through.
  void fallen_tick()
  {
    if (!torque_off_sent_) {
      if (torque_->service_is_ready()) {
        auto req = std::make_shared<SetBool::Request>();
        req->data = false;
        torque_off_sent_ = true;
        torque_->async_send_request(
          req, [this](rclcpp::Client<SetBool>::SharedFuture f) {
            if (f.get()->success) {
              RCLCPP_WARN(get_logger(), "torque off: robot is limp; call ~/reset to stand again");
            } else {
              RCLCPP_ERROR(get_logger(), "set_torque(false) failed: %s", f.get()->message.c_str());
              torque_off_sent_ = false;  // try again next tick
            }
          });
      } else {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 1000, "servos/set_torque not available; retrying");
      }
    }
    if (since(mode_time_) > 1.0) {publish_mode();}
  }

  // ~/reset: only a person brings the robot back after a fall (no automatic re-enable).
  void on_reset(Trigger::Response & res)
  {
    const auto t = tilt();
    if (mode_ != Mode::kFallen) {
      res.message = "not fallen";
    } else if (t && tilted(*t)) {
      res.message = "still tilted: stand the robot upright first";
    } else if (!torque_->service_is_ready()) {
      res.message = "servos/set_torque is not available";
    } else {
      auto req = std::make_shared<SetBool::Request>();
      req->data = true;
      torque_->async_send_request(
        req, [this](rclcpp::Client<SetBool>::SharedFuture f) {
          if (f.get()->success && mode_ == Mode::kFallen) {
            RCLCPP_INFO(get_logger(), "torque on after reset: standing up from the current pose");
            enter(Mode::kWaiting);
          } else {
            RCLCPP_ERROR(get_logger(), "reset: set_torque(true) failed, still fallen");
          }
        });
      res.success = true;
      res.message = "turning torque on, then standing up from the current pose";
    }
    RCLCPP_INFO(get_logger(), "reset requested: %s", res.message.c_str());
  }

  std::shared_ptr<Walk::Result> result() const
  {
    auto r = std::make_shared<Walk::Result>();
    r->steps_taken = mode_ == Mode::kWalking ? std::min(steps_done(gait_, since(t_mode_)),
      goal_steps_) : 0;
    r->success = false;
    return r;
  }

  void enter(Mode m)
  {
    mode_ = m;
    t_mode_ = Clock::now();
    if (cmd_) {start_ = *cmd_;}
    publish_mode();
  }

  // End the active walk goal (succeeded, canceled or aborted) and ease back to standing.
  void end_walk(const char * how)
  {
    auto r = result();
    r->success = std::string(how) == "succeeded";
    if (r->success) {
      goal_->succeed(r);
    } else if (std::string(how) == "canceled") {
      goal_->canceled(r);
    } else {
      goal_->abort(r);
    }
    RCLCPP_INFO(get_logger(), "walk %s after %d steps", how, r->steps_taken);
    goal_.reset();
    enter(Mode::kReturning);
  }

  Joints walking_target()
  {
    const double t = since(t_mode_);
    const double amp = ramp_cycles_ > 0 ? std::min(1.0, t * gait_.frequency / ramp_cycles_) : 1;
    const Joints off = gait_offsets(gait_, t);
    double dp = 0, dr = 0;  // balance: lean forward -> feet forward; lean right -> feet right
    if (const auto t = tilt(); t && (kp_ != 0 || kd_ != 0)) {
      dp = kp_ * t->second + kd_ * imu_->angular_velocity.y;
      dr = -(kp_ * t->first + kd_ * imu_->angular_velocity.x);
    }
    const Joints extra{dr, dp, dp, dr, dp, dp};
    Joints target{};
    for (std::size_t i = 0; i < target.size(); ++i) {
      target[i] = stand_[i] + dir_[i] * (amp * off[i] + extra[i]);
    }
    send_feedback();
    return target;
  }

  void send_feedback()
  {
    const int steps = std::min(steps_done(gait_, since(t_mode_)), goal_steps_);
    if (steps > feedback_step_) {
      feedback_step_ = steps;
      auto fb = std::make_shared<Walk::Feedback>();
      fb->current_step = steps;
      goal_->publish_feedback(fb);
    }
  }

  void tick()
  {
    if (mode_ == Mode::kFallen) {
      fallen_tick();
      return;
    }
    if (mode_ != Mode::kWaiting && check_fall()) {return;}
    if (mode_ == Mode::kWaiting) {
      if (!state_fresh()) {return;}  // never command before knowing where the joints are
      cmd_ = *measured_;
      enter(Mode::kStandingUp);
      RCLCPP_INFO(get_logger(), "joint_states received: easing to the stand pose");
    }

    Joints target = stand_;
    switch (mode_) {
      case Mode::kStandingUp:
        target = blend(start_, stand_, ease(since(t_mode_), stand_up_time_));
        if (since(t_mode_) >= stand_up_time_) {enter(Mode::kStanding);}
        break;
      case Mode::kWalking:
        if (goal_->is_canceling()) {
          end_walk("canceled");
        } else if (!state_fresh()) {
          RCLCPP_ERROR(get_logger(), "joint_states stopped while walking");
          end_walk("aborted");
        } else if (require_imu_ && !tilt()) {
          RCLCPP_ERROR(get_logger(), "imu/data stopped while walking: can't detect falls");
          end_walk("aborted");
        } else if (steps_done(gait_, since(t_mode_)) >= goal_steps_) {
          send_feedback();  // the last step's feedback goes out before the result
          end_walk("succeeded");
        } else {
          target = walking_target();
        }
        if (mode_ == Mode::kReturning) {target = start_;}
        break;
      case Mode::kReturning:
        target = blend(start_, stand_, ease(since(t_mode_), return_time_));
        if (since(t_mode_) >= return_time_) {enter(Mode::kStanding);}
        break;
      default:
        break;
    }

    cmd_ = limit_step(*cmd_, target, max_speed_ * dt_);
    std_msgs::msg::Float64MultiArray m;
    m.data.assign(cmd_->begin(), cmd_->end());
    cmd_pub_->publish(m);
    if (since(mode_time_) > 1.0) {publish_mode();}
  }

  void publish_mode()
  {
    std_msgs::msg::String m;
    m.data = mode_name(mode_);
    mode_pub_->publish(m);
    mode_time_ = Clock::now();
  }

  std::vector<std::string> names_;
  Joints stand_{}, dir_{}, start_{};
  std::optional<Joints> measured_, cmd_;
  std::optional<sensor_msgs::msg::Imu> imu_;
  Clock::time_point state_time_, imu_time_, t_mode_, mode_time_;
  GaitParams gait_;
  double dt_ = 0.02, stand_up_time_ = 2, return_time_ = 1.5, max_speed_ = 2, ramp_cycles_ = 1;
  double state_timeout_ = 0.5, kp_ = 0, kd_ = 0;
  double tilt_limit_ = 0.52, hold_time_ = 0.1, imu_timeout_ = 0.2;
  bool require_imu_ = true, torque_off_sent_ = false;
  std::optional<Clock::time_point> over_since_;
  Mode mode_ = Mode::kWaiting;
  std::shared_ptr<GoalHandle> goal_;
  int goal_steps_ = 0, feedback_step_ = 0;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp_action::Server<Walk>::SharedPtr walk_server_;
  rclcpp::Client<SetBool>::SharedPtr torque_;
  rclcpp::Service<Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace digirunner_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<digirunner_control::ClassicalController>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("classical_controller"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
