// State shared by the leaves of one tree run: skill clients, cube queue, limits and the event log.
#pragma once
#include <atomic>
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <agentic_bt_interfaces/action/skill.hpp>
#include <agentic_bt_interfaces/srv/locate.hpp>
#include <behaviortree_cpp/contrib/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace bt_executor
{
using json = nlohmann::json;
using Skill = agentic_bt_interfaces::action::Skill;
using Locate = agentic_bt_interfaces::srv::Locate;
using SteadyClock = std::chrono::steady_clock;

struct CubePose { double x = 0, y = 0, z = 0, yaw = 0; };
struct Cube { std::string name; CubePose pose; };

struct SkillResult
{
  bool success = false;
  std::string code, message;
  double sim_duration = 0, plan_wall_s = 0, gripper_width = 0;
};

// Per-run settings, overridable through context_json. All times are wall seconds.
struct Limits
{
  int max_looks = 4;
  int max_skill_calls = 200;
  double max_duration_s = 1800;
  double max_idle_s = 30;        // no skill or look in progress for this long
  double skill_timeout_s = 120;
  double locate_timeout_s = 180;
  double server_timeout_s = 3;
  double cancel_grace_s = 5;
  double box_inner = 0.18;
};
Limits parseLimits(const std::string & context_json);  // throws std::runtime_error

// One goal on a skill server. poll() must be called until done() so that late cancels go out.
class SkillCall
{
public:
  using Client = rclcpp_action::Client<Skill>;
  SkillCall(Client::SharedPtr client, const Skill::Goal & goal);
  void poll();
  void cancel();
  bool done();
  SkillResult result();

private:
  struct State { std::mutex m; bool done = false; SkillResult result; };
  Client::SharedPtr client_;
  std::shared_ptr<State> state_ = std::make_shared<State>();
  std::recursive_mutex m_;
  std::shared_future<rclcpp_action::ClientGoalHandle<Skill>::SharedPtr> future_;
  rclcpp_action::ClientGoalHandle<Skill>::SharedPtr handle_;
  bool cancel_requested_ = false, cancel_sent_ = false;
};

class Runtime
{
public:
  // extended: also offer the nodes for several boxes, safety pauses and waypoints (off by default,
  // so that /bt/describe, and with it the planner prompt, stays what it was).
  Runtime(rclcpp::Node & node, const std::string & skills_ns, const std::string & locate_service,
    bool extended = false);

  void beginRun(const Limits & limits);
  void poll();                                   // call once per tick
  void abort(const std::string & code, const std::string & message);  // first one wins
  bool aborted() const { return aborted_; }
  std::pair<std::string, std::string> abortReason();
  bool callsDone();                              // no skill is still running on a server
  void cancelCalls();
  double idleSeconds();
  void touch();                                  // a skill or look is in progress
  bool sensorAlive() const;                      // the intrusion sensor was heard from recently
  bool areaClear() const;                        // fail-safe: a silent sensor counts as an intrusion

  void event(json e);                            // adds the time stamps, stores and publishes
  json takeEvents();

  // Called around each skill so that the run knows what the arm is doing.
  void skillStarted(const std::string & skill, const Skill::Goal & goal);
  void skillFinished(const std::string & skill, const SkillResult & r);
  void failure(const std::string & code) { last_failure = code; }

  rclcpp::Node & node;
  rclcpp::Logger log;
  std::map<std::string, SkillCall::Client::SharedPtr> clients;
  rclcpp::Client<Locate>::SharedPtr locate;
  std::shared_ptr<SkillCall> active;
  Limits limits;

  std::deque<Cube> queue;
  std::optional<CubePose> box;
  std::map<std::string, CubePose> boxes;  // by name, if the look reports several
  const bool extended;
  bool paused = false;         // set by PauseUnlessClear while it ticks its child
  std::vector<std::string> done, failed;
  int looks = 0, skill_calls = 0;
  int last_look_cubes = -1;    // -1: never looked
  bool clean_look = false;     // the last look found no cubes and nothing was handled since
  bool homed = false;          // last arm motion was a successful home
  bool holding = false;        // best knowledge: a cube is between the fingers
  std::string cube;            // cube being handled, "" if none
  CubePose grasp_pose;         // where the held cube was picked up
  std::string last_failure;

private:
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr intrusion_sub_;
  std::atomic<bool> intruded_{true};
  std::atomic<int64_t> heard_ns_{0};             // steady clock, 0 = never
  std::mutex event_m_, abort_m_;
  json events_ = json::array();
  bool truncated_ = false;
  std::atomic<bool> aborted_{false};
  std::string abort_code_, abort_message_;
  SteadyClock::time_point last_activity_;
};

// Runs one skill without blocking: waits for the previous skill to stop, finds the server,
// sends the goal, enforces the timeout. poll() returns the result once.
// While rt.paused is set the skill is cancelled and the arm holds; afterwards the same goal is sent
// again from where the arm stands.
class SkillRunner
{
public:
  explicit SkillRunner(Runtime & rt) : rt_(rt) {}
  void start(const std::string & skill, const Skill::Goal & goal);
  std::optional<SkillResult> poll();
  void halt();
  bool busy() const { return phase_ != Phase::Idle; }

private:
  enum class Phase { Idle, WaitPrevious, WaitServer, Running, Cancelling, Pausing, Paused };
  std::optional<SkillResult> finish(SkillResult r);
  std::optional<SkillResult> pollPaused();
  double elapsed() const;
  void enter(Phase p);
  Runtime & rt_;
  std::string skill_;
  Skill::Goal goal_;
  std::shared_ptr<SkillCall> call_;
  Phase phase_ = Phase::Idle;
  SteadyClock::time_point since_;
  std::optional<SkillResult> released_;          // a drop that was paused after the release
  double spent_sim_ = 0, spent_plan_ = 0;        // motion and planning before a pause
};

Skill::Goal poseGoal(const CubePose & p);
}  // namespace bt_executor
