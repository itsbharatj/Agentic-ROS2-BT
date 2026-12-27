#include "runtime.hpp"

#include <cmath>

namespace bt_executor
{
namespace
{
constexpr size_t kMaxStoredEvents = 20000;
constexpr double kSensorMaxAge = 1.0;  // seconds without a message until the sensor counts as dead
constexpr double kOpenWidth = 0.065;  // wider than the diagonal of a 0.04 cube: nothing is held
double since(SteadyClock::time_point t)
{
  return std::chrono::duration<double>(SteadyClock::now() - t).count();
}
}  // namespace

Limits parseLimits(const std::string & text)
{
  Limits l;
  if (text.find_first_not_of(" \t\r\n") == std::string::npos) return l;
  json j;
  try {
    j = json::parse(text);
  } catch (const std::exception & e) {
    throw std::runtime_error(std::string("context_json is not valid JSON: ") + e.what());
  }
  if (!j.is_object()) throw std::runtime_error("context_json must be a JSON object");
  auto num = [&](const char * key, auto & out, double lo) {
      if (!j.contains(key)) return;
      if (!j[key].is_number() || j[key].get<double>() < lo) {
        throw std::runtime_error(std::string("context_json: ") + key + " must be a number >= " +
                std::to_string(lo));
      }
      out = j[key].get<std::decay_t<decltype(out)>>();
    };
  num("max_looks", l.max_looks, 1);
  num("max_skill_calls", l.max_skill_calls, 1);
  num("max_duration_s", l.max_duration_s, 0.1);
  num("max_idle_s", l.max_idle_s, 0.1);
  num("skill_timeout_s", l.skill_timeout_s, 0.1);
  num("locate_timeout_s", l.locate_timeout_s, 0.1);
  num("server_timeout_s", l.server_timeout_s, 0);
  return l;
}

Skill::Goal poseGoal(const CubePose & p)
{
  Skill::Goal g;
  g.target.position.x = p.x;
  g.target.position.y = p.y;
  g.target.position.z = p.z;
  g.target.orientation.z = std::sin(p.yaw / 2);
  g.target.orientation.w = std::cos(p.yaw / 2);
  return g;
}

// ---- SkillCall
SkillCall::SkillCall(Client::SharedPtr client, const Skill::Goal & goal) : client_(client)
{
  Client::SendGoalOptions opt;
  // Captures only the state, not this object, so no reference cycle with the goal handle.
  opt.result_callback = [s = state_](const auto & w) {
      std::lock_guard lk(s->m);
      if (w.result) {
        const auto & r = *w.result;
        s->result = {r.success, r.failure_code, r.message, r.sim_duration, r.plan_wall_s,
          r.gripper_width};
      }
      if (w.code != rclcpp_action::ResultCode::SUCCEEDED) s->result.success = false;
      if (s->result.success) s->result.code.clear();
      else if (s->result.code.empty()) s->result.code = "aborted";
      s->done = true;
    };
  future_ = client_->async_send_goal(goal, opt);
}

void SkillCall::poll()
{
  std::lock_guard lk(m_);
  if (!handle_ && future_.valid() &&
    future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    handle_ = future_.get();
    future_ = {};
    if (!handle_) {
      std::lock_guard slk(state_->m);
      state_->result.code = "aborted";
      state_->result.message = "the skill server rejected the goal";
      state_->done = true;
    }
  }
  if (cancel_requested_ && !cancel_sent_ && handle_ && !done()) {
    cancel_sent_ = true;
    try {
      client_->async_cancel_goal(handle_);
    } catch (const std::exception &) {  // already finished
    }
  }
}

void SkillCall::cancel()
{
  std::lock_guard lk(m_);
  cancel_requested_ = true;
  poll();
}

bool SkillCall::done()
{
  std::lock_guard lk(state_->m);
  return state_->done;
}

SkillResult SkillCall::result()
{
  std::lock_guard lk(state_->m);
  return state_->result;
}

// ---- Runtime
Runtime::Runtime(rclcpp::Node & n, const std::string & ns, const std::string & locate_service,
  bool ext)
: node(n), log(n.get_logger()), extended(ext)
{
  if (extended) {
    clients["move_to"] = rclcpp_action::create_client<Skill>(&n, ns + "/move_to");
    intrusion_sub_ = n.create_subscription<std_msgs::msg::Bool>("/safety/intrusion", 10,
        [this](const std_msgs::msg::Bool & m) {
          intruded_ = m.data;
          heard_ns_ = SteadyClock::now().time_since_epoch().count();
        });
  }
  for (const char * s : {"home", "approach", "grasp", "carry", "place_at", "replay"}) {
    clients[s] = rclcpp_action::create_client<Skill>(&n, ns + "/" + s);
  }
  locate = n.create_client<Locate>(locate_service);
  pub_ = n.create_publisher<std_msgs::msg::String>("/bt/events", rclcpp::QoS(1000).reliable());
}

void Runtime::beginRun(const Limits & l)
{
  limits = l;
  queue.clear();
  box.reset();
  boxes.clear();
  paused = false;
  done.clear();
  failed.clear();
  looks = skill_calls = 0;
  last_look_cubes = -1;
  clean_look = homed = holding = false;
  last_failure.clear();
  cube.clear();
  active.reset();
  {
    std::lock_guard lk(event_m_);
    events_ = json::array();
    truncated_ = false;
  }
  std::lock_guard lk(abort_m_);
  aborted_ = false;
  abort_code_.clear();
  abort_message_.clear();
  last_activity_ = SteadyClock::now();
}

void Runtime::poll()
{
  if (active) active->poll();
}

void Runtime::abort(const std::string & code, const std::string & message)
{
  std::lock_guard lk(abort_m_);
  if (aborted_) return;
  abort_code_ = code;
  abort_message_ = message;
  aborted_ = true;
}

std::pair<std::string, std::string> Runtime::abortReason()
{
  std::lock_guard lk(abort_m_);
  return {abort_code_, abort_message_};
}

bool Runtime::callsDone() {return !active || active->done();}
void Runtime::cancelCalls() {if (active && !active->done()) active->cancel();}

double Runtime::idleSeconds()
{
  std::lock_guard lk(abort_m_);
  return since(last_activity_);
}

void Runtime::touch()
{
  std::lock_guard lk(abort_m_);
  last_activity_ = SteadyClock::now();
}

bool Runtime::sensorAlive() const
{
  const int64_t t = heard_ns_;
  return t != 0 && since(SteadyClock::time_point(SteadyClock::duration(t))) < kSensorMaxAge;
}

bool Runtime::areaClear() const {return sensorAlive() && !intruded_;}

void Runtime::event(json e)
{
  const auto wall = std::chrono::system_clock::now().time_since_epoch();
  std::lock_guard lk(event_m_);
  e["t"] = node.now().seconds();  // sim time if use_sim_time, else wall time
  e["wall"] = std::chrono::duration<double>(wall).count();
  std_msgs::msg::String m;
  m.data = e.dump(-1, ' ', false, json::error_handler_t::replace);
  pub_->publish(m);
  if (events_.size() < kMaxStoredEvents || e.value("node", "") == "_run") {
    events_.push_back(std::move(e));
  } else if (!truncated_) {
    truncated_ = true;
    events_.push_back({{"t", e["t"]}, {"node", "_run"}, {"name", "events_truncated"},
        {"from", ""}, {"to", ""}});
  }
}

json Runtime::takeEvents()
{
  std::lock_guard lk(event_m_);
  return std::exchange(events_, json::array());
}

void Runtime::skillStarted(const std::string & skill, const Skill::Goal & goal)
{
  homed = false;
  if (skill == "home" || skill == "approach" || skill == "grasp") holding = false;
  if (skill != "home") clean_look = false;
  if (skill == "grasp") {
    grasp_pose = {goal.target.position.x, goal.target.position.y, goal.target.position.z,
      2 * std::atan2(goal.target.orientation.z, goal.target.orientation.w)};
  }
}

void Runtime::skillFinished(const std::string & skill, const SkillResult & r)
{
  if (skill == "home") homed = r.success;
  if (skill == "grasp") holding = r.success;
  if ((skill == "place_at" || skill == "replay") && (r.success || r.gripper_width > kOpenWidth)) {
    holding = false;
  }
  if (r.code == "dropped") holding = false;
  if (!r.success) last_failure = r.code;
}

// ---- SkillRunner
void SkillRunner::enter(Phase p)
{
  phase_ = p;
  since_ = SteadyClock::now();
}

double SkillRunner::elapsed() const {return since(since_);}

void SkillRunner::start(const std::string & skill, const Skill::Goal & goal)
{
  skill_ = skill;
  goal_ = goal;
  call_.reset();
  released_.reset();
  spent_sim_ = spent_plan_ = 0;
  enter(Phase::WaitPrevious);
}

std::optional<SkillResult> SkillRunner::finish(SkillResult r)
{
  phase_ = Phase::Idle;
  r.sim_duration += spent_sim_;
  r.plan_wall_s += spent_plan_;
  rt_.skillFinished(skill_, r);
  if (!r.success) {
    RCLCPP_WARN(rt_.log, "skill %s failed: %s (%s)", skill_.c_str(), r.code.c_str(),
      r.message.c_str());
  }
  return r;
}

std::optional<SkillResult> SkillRunner::poll()
{
  if (phase_ == Phase::Idle) return std::nullopt;
  if (rt_.paused || phase_ == Phase::Pausing || phase_ == Phase::Paused) return pollPaused();
  rt_.touch();
  if (phase_ == Phase::WaitPrevious) {
    if (!rt_.callsDone()) {
      if (elapsed() < rt_.limits.cancel_grace_s) return std::nullopt;
      rt_.abort("cancel_unconfirmed", "the previous skill did not stop after it was cancelled");
      return finish({false, "aborted", "the previous skill is still running", 0, 0, 0});
    }
    if (rt_.aborted()) return finish({false, "aborted", "the run is ending", 0, 0, 0});
    if (rt_.skill_calls >= rt_.limits.max_skill_calls) {
      rt_.abort("max_skill_calls", "more than " + std::to_string(rt_.limits.max_skill_calls) +
        " skill calls; the tree is probably looping");
      return finish({false, "aborted", "skill call limit reached", 0, 0, 0});
    }
    enter(Phase::WaitServer);
  }
  if (phase_ == Phase::WaitServer) {
    auto & client = rt_.clients.at(skill_);
    if (!client->action_server_is_ready()) {
      if (elapsed() < rt_.limits.server_timeout_s) return std::nullopt;
      const std::string msg = "no action server for skill '" + skill_ + "'";
      // A missing replay server is survivable (PlaceAt does the same job); any other is not,
      // and looping on it would only waste looks.
      if (skill_ != "replay") rt_.abort("server_unavailable", msg);
      return finish({false, "server_unavailable", msg, 0, 0, 0});
    }
    rt_.skillStarted(skill_, goal_);
    ++rt_.skill_calls;
    call_ = std::make_shared<SkillCall>(client, goal_);
    rt_.active = call_;
    enter(Phase::Running);
  }
  call_->poll();
  if (call_->done()) {
    auto r = call_->result();
    if (phase_ == Phase::Cancelling && !r.success) {
      r.code = "timeout";
      r.message = "no result within " + std::to_string(rt_.limits.skill_timeout_s) + " s";
    }
    return finish(r);
  }
  if (phase_ == Phase::Running && elapsed() > rt_.limits.skill_timeout_s) {
    call_->cancel();
    enter(Phase::Cancelling);
  } else if (phase_ == Phase::Cancelling && elapsed() > rt_.limits.cancel_grace_s) {
    rt_.abort("timeout", "skill '" + skill_ + "' timed out and did not confirm the cancel");
    return finish({false, "timeout", "timed out, cancel not confirmed", 0, 0, 0});
  }
  return std::nullopt;
}

// Returns a result only if the skill had ended by itself before the stop reached it.
std::optional<SkillResult> SkillRunner::pollPaused()
{
  if (phase_ == Phase::WaitPrevious || phase_ == Phase::WaitServer) {
    enter(Phase::Paused);  // nothing was sent yet
  } else if (phase_ == Phase::Running) {
    call_->cancel();
    enter(Phase::Pausing);
  }
  if (phase_ == Phase::Pausing) {
    call_->poll();
    if (!call_->done()) {
      if (elapsed() < rt_.limits.cancel_grace_s) return std::nullopt;
      rt_.abort("cancel_unconfirmed", "skill '" + skill_ + "' did not stop when the area was entered");
      return finish({false, "aborted", "did not stop when the area was entered", 0, 0, 0});
    }
    auto r = call_->result();
    if (r.success || r.code != "aborted") return finish(r);
    if ((skill_ == "place_at" || skill_ == "replay") && r.gripper_width > kOpenWidth) {
      // The cube was let go before the stop; only the way back is missing, and nothing needs it.
      r.success = true;
      r.code.clear();
      r.message = "stopped after the release; the return move was left out";
      released_ = r;
    } else {
      spent_sim_ += r.sim_duration;
      spent_plan_ += r.plan_wall_s;
    }
    enter(Phase::Paused);
  }
  if (rt_.paused) return std::nullopt;
  if (released_) return finish(*released_);
  enter(Phase::WaitPrevious);
  return std::nullopt;
}

void SkillRunner::halt()
{
  if (phase_ != Phase::Idle && call_ && !call_->done()) call_->cancel();
  phase_ = Phase::Idle;
}
}  // namespace bt_executor
