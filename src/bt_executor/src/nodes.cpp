#include "nodes.hpp"

#include <algorithm>
#include <cmath>

template<> bt_executor::CubePose BT::convertFromString(StringView str)
{
  const auto p = splitString(str, ';');
  if (p.size() != 4) {
    throw RuntimeError("a pose is written \"x;y;z;yaw\" (metres, radians), got \"", str, "\"");
  }
  bt_executor::CubePose c{convertFromString<double>(p[0]), convertFromString<double>(p[1]),
    convertFromString<double>(p[2]), convertFromString<double>(p[3])};
  if (!std::isfinite(c.x + c.y + c.z + c.yaw)) throw RuntimeError("pose values must be finite");
  return c;
}

namespace bt_executor
{
namespace
{
using BT::NodeStatus;
using std::string;

template<typename T> T need(const BT::TreeNode & n, const string & port)
{
  auto v = n.getInput<T>(port);
  if (!v) throw BT::RuntimeError(n.registrationName(), ": port ", port, ": ", v.error());
  return *v;
}

// Base of the leaves that move the arm: optional safety steps first, then the skill itself.
class ArmLeaf : public BT::StatefulActionNode, public EventDetails
{
public:
  ArmLeaf(const string & name, const BT::NodeConfig & cfg, Runtime & rt, string skill)
  : StatefulActionNode(name, cfg), rt_(rt), skill_(std::move(skill)), runner_(rt) {}

protected:
  virtual Skill::Goal goal() {return Skill::Goal();}
  // Non-empty: fail with this code without moving.
  virtual string refuse() {return "";}

  // Home and Approach open the gripper. If a cube is still held (place failed, say), put it back
  // where it was picked up instead of letting it fall from wherever the arm is.
  bool putBackFirst()
  {
    if (!rt_.holding) return false;
    CubePose p = rt_.grasp_pose;
    p.z += 0.005;
    runner_.start("place_at", poseGoal(p));
    auto_step_ = "PlaceAt";
    auto_name_ = "auto_put_back";
    autoEvent("IDLE", "RUNNING");
    return true;
  }

  void autoEvent(const char * from, const char * to, const json & extra = json::object())
  {
    json e{{"node", auto_step_}, {"name", auto_name_}, {"from", from}, {"to", to}, {"auto", true},
      {"owner_uid", UID()}};  // not "uid": this step is not a node of the tree
    e.update(extra);
    rt_.event(e);
  }

  // The fields the experiment runner relies on (contract, clarification 2).
  json resultJson(const string & skill, const SkillResult & r) const
  {
    json j{{"skill", skill}, {"success", r.success}, {"failure_code", r.code},
      {"message", r.message}, {"sim_duration", r.sim_duration}, {"plan_wall_s", r.plan_wall_s},
      {"gripper_width", r.gripper_width}};
    if (!rt_.cube.empty()) j["cube"] = rt_.cube;
    return j;
  }

  // True once an automatic step has finished (or none was running).
  bool autoStepDone()
  {
    if (auto_step_.empty()) return true;
    auto r = runner_.poll();
    if (!r) return false;
    autoEvent("RUNNING", r->success ? "SUCCESS" : "FAILURE",
      resultJson(auto_step_ == "Home" ? "home" : "place_at", *r));
    auto_step_.clear();
    return true;
  }

  NodeStatus onStart() override
  {
    details = json::object();
    auto_step_.clear();
    started_ = false;
    goal_ = goal();
    if (const auto code = refuse(); !code.empty()) {
      details = resultJson(skill_, {false, code, "refused without moving", 0, 0, 0});
      if (rt_.last_failure.empty()) rt_.failure(code);
      return NodeStatus::FAILURE;
    }
    if (skill_ == "home" || skill_ == "approach") putBackFirst();
    return onRunning();
  }

  NodeStatus onRunning() override
  {
    if (!started_) {
      if (!autoStepDone()) return NodeStatus::RUNNING;
      runner_.start(skill_, goal_);
      started_ = true;
    }
    auto r = runner_.poll();
    if (!r) return NodeStatus::RUNNING;
    details = resultJson(skill_, *r);
    return r->success ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }

  void onHalted() override
  {
    if (!auto_step_.empty()) autoEvent("RUNNING", "IDLE");
    auto_step_.clear();
    details = {{"halted", true}};
    runner_.halt();
  }

  Runtime & rt_;
  string skill_;
  SkillRunner runner_;
  Skill::Goal goal_;
  string auto_step_, auto_name_;
  bool started_ = false;
};

struct Home : ArmLeaf
{
  Home(const string & n, const BT::NodeConfig & c, Runtime & rt) : ArmLeaf(n, c, rt, "home") {}
  static BT::PortsList providedPorts() {return {};}
};

struct Approach : ArmLeaf
{
  Approach(const string & n, const BT::NodeConfig & c, Runtime & rt)
  : ArmLeaf(n, c, rt, "approach") {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<CubePose>("target", "cube pose from NextCube")};
  }
  Skill::Goal goal() override {return poseGoal(need<CubePose>(*this, "target"));}
};

struct Grasp : ArmLeaf
{
  Grasp(const string & n, const BT::NodeConfig & c, Runtime & rt) : ArmLeaf(n, c, rt, "grasp") {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<CubePose>("target", "the same cube pose as Approach")};
  }
  Skill::Goal goal() override {return poseGoal(need<CubePose>(*this, "target"));}
};

struct Carry : ArmLeaf
{
  Carry(const string & n, const BT::NodeConfig & c, Runtime & rt) : ArmLeaf(n, c, rt, "carry") {}
  static BT::PortsList providedPorts() {return {};}
  string refuse() override {return rt_.holding ? "" : "not_holding";}
};

string recordingName(const string & s)
{
  if (!std::all_of(s.begin(), s.end(), [](unsigned char c) {
      return std::isalnum(c) || c == '_' || c == '-';
    }))
  {
    throw BT::RuntimeError("recording names may only use letters, digits, _ and -: ", s);
  }
  return s;
}

struct PlaceAt : ArmLeaf
{
  PlaceAt(const string & n, const BT::NodeConfig & c, Runtime & rt)
  : ArmLeaf(n, c, rt, "place_at") {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<CubePose>("target", "where to release, normally {box_pose}; its z is not used"),
      BT::InputPort<double>("release_height", 0.12, "fingertip z at release, metres"),
      BT::InputPort<string>("record_as", "", "save the executed segment under this name")};
  }
  Skill::Goal goal() override
  {
    auto g = poseGoal(need<CubePose>(*this, "target"));
    g.target.position.z = need<double>(*this, "release_height");
    g.record_as = recordingName(need<string>(*this, "record_as"));
    return g;
  }
  string refuse() override {return rt_.holding ? "" : "not_holding";}
};

struct ReplaySegment : ArmLeaf
{
  ReplaySegment(const string & n, const BT::NodeConfig & c, Runtime & rt)
  : ArmLeaf(n, c, rt, "replay") {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<string>("recording", "name that PlaceAt saved with record_as")};
  }
  Skill::Goal goal() override
  {
    Skill::Goal g;
    g.recording = recordingName(need<string>(*this, "recording"));
    return g;
  }
  string refuse() override
  {
    if (goal_.recording.empty()) return "no_recording";
    return rt_.holding ? "" : "not_holding";
  }
};

CubePose parsePose(const json & j, const string & what)
{
  try {
    return {j.at("x").get<double>(), j.at("y").get<double>(), j.at("z").get<double>(),
      j.at("yaw").get<double>()};
  } catch (const json::exception &) {
    throw std::runtime_error(what + " needs numeric x, y, z, yaw");
  }
}

// Straight-line move of the fingertips, e.g. to carry a cube around an area.
struct MoveVia : ArmLeaf
{
  MoveVia(const string & n, const BT::NodeConfig & c, Runtime & rt) : ArmLeaf(n, c, rt, "move_to") {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("x", "metres"), BT::InputPort<double>("y", "metres"),
      BT::InputPort<double>("height", 0.15, "fingertip height, metres")};
  }
  Skill::Goal goal() override
  {
    CubePose p{need<double>(*this, "x"), need<double>(*this, "y"), need<double>(*this, "height"),
      rt_.holding ? rt_.grasp_pose.yaw : 0.0};
    auto g = poseGoal(p);
    g.value = 0.12;  // lift straight up to here first
    return g;
  }
};

class LocateObjects : public ArmLeaf
{
public:
  LocateObjects(const string & n, const BT::NodeConfig & c, Runtime & rt)
  : ArmLeaf(n, c, rt, "home") {}
  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<CubePose>("box_pose", "box centre, for PlaceAt")};
  }

private:
  enum class Phase { Arm, Server, Wait };

  NodeStatus fail(const string & code, const string & msg)
  {
    details = {{"failure_code", code}, {"message", msg}, {"look", rt_.looks}};
    rt_.failure(code);
    RCLCPP_WARN(rt_.log, "LocateObjects failed: %s (%s)", code.c_str(), msg.c_str());
    return NodeStatus::FAILURE;
  }

  NodeStatus onStart() override
  {
    details = json::object();
    auto_step_.clear();
    rt_.queue.clear();  // old poses are stale from here on
    if (rt_.looks >= rt_.limits.max_looks) {
      const string msg = "already looked " + std::to_string(rt_.looks) + " times (max_looks)";
      rt_.abort("max_looks", msg);
      return fail("max_looks", msg);
    }
    phase_ = Phase::Arm;
    home_sent_ = false;
    putBackFirst();
    return onRunning();
  }

  NodeStatus onRunning() override
  {
    if (phase_ == Phase::Arm) {
      if (!autoStepDone()) return NodeStatus::RUNNING;
      // The arm blocks the camera, so never look unless it is home.
      if (!rt_.homed) {
        if (home_sent_) return fail("arm_not_home", "could not move the arm out of the view");
        home_sent_ = true;
        auto_step_ = "Home";
        auto_name_ = "auto_home";
        autoEvent("IDLE", "RUNNING");
        runner_.start("home", Skill::Goal());
        return NodeStatus::RUNNING;
      }
      rt_.cube.clear();
      phase_ = Phase::Server;
      since_ = SteadyClock::now();
    }
    rt_.touch();
    const double t = std::chrono::duration<double>(SteadyClock::now() - since_).count();
    if (phase_ == Phase::Server) {
      if (!rt_.locate->service_is_ready()) {
        if (t < rt_.limits.server_timeout_s) return NodeStatus::RUNNING;
        rt_.abort("server_unavailable", "no locate service");
        return fail("server_unavailable", "no locate service");
      }
      ++rt_.looks;
      rt_.clean_look = false;
      auto f = rt_.locate->async_send_request(std::make_shared<Locate::Request>());
      request_id_ = f.request_id;
      future_ = f.future.share();
      phase_ = Phase::Wait;
      since_ = SteadyClock::now();
      return NodeStatus::RUNNING;
    }
    if (future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      if (t < rt_.limits.locate_timeout_s) return NodeStatus::RUNNING;
      rt_.locate->remove_pending_request(request_id_);
      return fail("timeout", "no answer from the locate service");
    }
    const auto res = future_.get();
    if (!res->success) return fail("locate_failed", res->objects_json);
    try {
      return accept(json::parse(res->objects_json));
    } catch (const std::exception & e) {
      return fail("bad_objects", e.what());
    }
  }

  void onHalted() override
  {
    if (phase_ == Phase::Wait) rt_.locate->remove_pending_request(request_id_);
    ArmLeaf::onHalted();
  }

  NodeStatus accept(const json & j)
  {
    if (!j.is_object() || !j.contains("cubes") || !j["cubes"].is_array()) {
      throw std::runtime_error("objects_json needs a list \"cubes\"");
    }
    if (!j.contains("box")) throw std::runtime_error("objects_json needs \"box\"");
    rt_.box = parsePose(j["box"], "box");
    rt_.boxes.clear();
    if (j.contains("boxes") && j["boxes"].is_object()) {
      for (const auto & [name, p] : j["boxes"].items()) rt_.boxes[name] = parsePose(p, name);
    }
    std::deque<Cube> cubes;
    json names = json::array(), ignored = json::array();
    for (const auto & v : j["cubes"]) {
      const Cube c{v.at("name").get<string>(), parsePose(v, "a cube")};
      // Already in the box: nothing to do.
      const auto inside = [&](const CubePose & b) {
          const double dx = c.pose.x - b.x, dy = c.pose.y - b.y;
          const double cs = std::cos(b.yaw), sn = std::sin(b.yaw), h = rt_.limits.box_inner / 2;
          return std::abs(cs * dx + sn * dy) < h && std::abs(-sn * dx + cs * dy) < h;
        };
      if (inside(*rt_.box) || std::any_of(rt_.boxes.begin(), rt_.boxes.end(),
        [&](const auto & b) {return inside(b.second);}))
      {
        ignored.push_back(c.name);
      } else {
        cubes.push_back(c);
        names.push_back(c.name);
      }
    }
    rt_.queue = std::move(cubes);
    rt_.last_look_cubes = static_cast<int>(rt_.queue.size());
    rt_.clean_look = rt_.queue.empty();
    setOutput("box_pose", *rt_.box);
    details = {{"look", rt_.looks}, {"cubes", names}, {"ignored_in_box", ignored}};
    return NodeStatus::SUCCESS;
  }

  Phase phase_ = Phase::Arm;
  bool home_sent_ = false;
  SteadyClock::time_point since_;
  int64_t request_id_ = 0;
  std::shared_future<Locate::Response::SharedPtr> future_;
};

// First queued cube whose name is in "a;b;c"; an empty list means any cube.
std::deque<Cube>::iterator findCube(std::deque<Cube> & queue, const string & only)
{
  if (only.empty()) return queue.begin();
  std::vector<string> names;
  for (const auto & p : BT::splitString(only, ';')) {
    const string n(p);
    const auto a = n.find_first_not_of(' ');
    if (a != string::npos) names.push_back(n.substr(a, n.find_last_not_of(' ') - a + 1));
  }
  return std::find_if(queue.begin(), queue.end(), [&](const Cube & c) {
             return std::find(names.begin(), names.end(), c.name) != names.end();
           });
}

struct HasNextCube : BT::ConditionNode
{
  HasNextCube(const string & n, const BT::NodeConfig & c, Runtime & rt)
  : ConditionNode(n, c), rt_(rt) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<string>("only", "", "look only for these cubes, names separated by ;")};
  }
  NodeStatus tick() override
  {
    return findCube(rt_.queue, need<string>(*this, "only")) == rt_.queue.end() ?
           NodeStatus::FAILURE : NodeStatus::SUCCESS;
  }
  Runtime & rt_;
};

struct NextCube : BT::SyncActionNode, EventDetails
{
  NextCube(const string & n, const BT::NodeConfig & c, Runtime & rt)
  : SyncActionNode(n, c), rt_(rt) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<string>("only", "", "take only one of these cubes, names separated by ;"),
      BT::OutputPort<string>("cube", "cube name"),
      BT::OutputPort<CubePose>("pose", "cube pose, for Approach and Grasp")};
  }
  NodeStatus tick() override
  {
    details = json::object();
    const auto it = findCube(rt_.queue, need<string>(*this, "only"));
    if (it == rt_.queue.end()) return NodeStatus::FAILURE;
    const Cube c = *it;
    rt_.queue.erase(it);
    rt_.cube = c.name;
    setOutput("cube", c.name);
    setOutput("pose", c.pose);
    details = {{"cube", c.name}, {"pose", {c.pose.x, c.pose.y, c.pose.yaw}}};
    return NodeStatus::SUCCESS;
  }
  Runtime & rt_;
};

struct MarkDone : BT::SyncActionNode, EventDetails
{
  MarkDone(const string & n, const BT::NodeConfig & c, Runtime & rt)
  : SyncActionNode(n, c), rt_(rt) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<string>("cube", "cube name from NextCube")};
  }
  NodeStatus tick() override
  {
    const auto cube = need<string>(*this, "cube");
    rt_.done.push_back(cube);
    rt_.cube.clear();
    details = {{"cube", cube}};
    return NodeStatus::SUCCESS;
  }
  Runtime & rt_;
};

struct RecordFailure : BT::SyncActionNode, EventDetails
{
  RecordFailure(const string & n, const BT::NodeConfig & c, Runtime & rt)
  : SyncActionNode(n, c), rt_(rt) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<string>("cube", "cube name from NextCube"),
      BT::InputPort<string>("reason", "", "optional note")};
  }
  NodeStatus tick() override
  {
    const auto cube = need<string>(*this, "cube");
    rt_.failed.push_back(cube);
    details = {{"cube", cube}, {"failure_code", rt_.last_failure},
      {"reason", need<string>(*this, "reason")}};
    return NodeStatus::SUCCESS;
  }
  Runtime & rt_;
};

struct BoxPose : BT::SyncActionNode, EventDetails
{
  BoxPose(const string & n, const BT::NodeConfig & c, Runtime & rt)
  : SyncActionNode(n, c), rt_(rt) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<string>("box", "box name"),
      BT::OutputPort<CubePose>("pose", "box centre, for PlaceAt")};
  }
  NodeStatus tick() override
  {
    const auto name = need<string>(*this, "box");
    details = {{"box", name}};
    const auto it = rt_.boxes.find(name);
    if (it == rt_.boxes.end()) {
      details["failure_code"] = "box_not_seen";
      rt_.failure("box_not_seen");
      return NodeStatus::FAILURE;
    }
    setOutput("pose", it->second);
    return NodeStatus::SUCCESS;
  }
  Runtime & rt_;
};

struct AreaClear : BT::ConditionNode
{
  AreaClear(const string & n, const BT::NodeConfig & c, Runtime & rt) : ConditionNode(n, c), rt_(rt) {}
  static BT::PortsList providedPorts() {return {};}
  NodeStatus tick() override {return rt_.areaClear() ? NodeStatus::SUCCESS : NodeStatus::FAILURE;}
  Runtime & rt_;
};

// Ticks its child all the time; while the area is not clear, skills below it are stopped (see
// SkillRunner), so the child stays RUNNING and goes on where it was.
struct PauseUnlessClear : BT::DecoratorNode
{
  PauseUnlessClear(const string & n, const BT::NodeConfig & c, Runtime & rt)
  : DecoratorNode(n, c), rt_(rt) {}
  static BT::PortsList providedPorts() {return {};}

  NodeStatus tick() override
  {
    setStatus(NodeStatus::RUNNING);
    const bool clear = rt_.areaClear(), outer = rt_.paused;
    if (clear == paused_) report(!clear);
    if (!clear && rt_.sensorAlive()) rt_.touch();  // waiting for a live sensor is not a stuck tree
    rt_.paused = outer || !clear;
    const auto s = child_node_->executeTick();
    rt_.paused = outer;
    if (BT::isStatusCompleted(s)) resetChild();
    return s;
  }

  void halt() override
  {
    if (paused_) report(false);
    DecoratorNode::halt();
  }

private:
  void report(bool paused)
  {
    paused_ = paused;
    rt_.event({{"node", "_safety"}, {"name", "pause"}, {"from", paused ? "IDLE" : "RUNNING"},
        {"to", paused ? "RUNNING" : "SUCCESS"}, {"auto", true}, {"owner_uid", UID()},
        {"sensor_alive", rt_.sensorAlive()}});
  }
  Runtime & rt_;
  bool paused_ = false;
};
}  // namespace

bool isExtendedPort(const string & node, const string & port)
{
  return port == "only" && (node == "NextCube" || node == "HasNextCube");
}

std::vector<LeafDoc> leafDocs(bool extended)
{
  std::vector<LeafDoc> docs = {
    {"LocateObjects", "Take a picture and find the cubes still on the table and the box. Refills "
      "the cube queue. SUCCESS whenever the look worked, even with 0 cubes (check HasNextCube); "
      "FAILURE if looking failed. Each look is slow and costs money; looks are capped. Put Home "
      "right before it.", true},
    {"HasNextCube", "Condition: SUCCESS if the queue still has a cube, else FAILURE.", false},
    {"NextCube", "Take the next cube from the queue. FAILURE if the queue is empty.", false},
    {"Home", "Move the arm out of the camera view and open the gripper.", true},
    {"Approach", "Move to 0.10 m above the cube with the gripper open.", true},
    {"Grasp", "Go straight down and close. FAILURE (missed_grasp) if no cube is held; do Approach "
      "again before another try.", true},
    {"Carry", "Lift the held cube and go to the fixed carry pose. FAILURE (dropped) if lost.",
      true},
    {"PlaceAt", "From the carry pose: move above target, release, return to the carry pose. With "
      "record_as the motion is saved for ReplaySegment.", true},
    {"ReplaySegment", "From the carry pose: replay a saved motion, no planning. FAILURE "
      "(no_recording) if it does not exist yet, so put PlaceAt after it in a Fallback.", true},
    {"MarkDone", "Note that this cube was put in the box.", false},
    {"RecordFailure", "Note that this cube failed and is skipped; the next look finds it again.",
      false},
    {"BoxPose", "Get the pose of one box by name, as seen in the last look. FAILURE if that look did "
      "not find the box.", false, true},
    {"MoveVia", "Lift straight up to 0.12 if lower, then move the fingertips in a straight line to "
      "(x, y, height), keeping what is held. FAILURE (no_plan) if out of reach, (dropped) if lost.",
      true, true},
    {"AreaClear", "Condition: SUCCESS while the intrusion sensor reports a clear area, FAILURE "
      "during an intrusion or if the sensor is silent.", false, true},
  };
  if (!extended) {
    docs.erase(std::remove_if(docs.begin(), docs.end(), [](const auto & d) {return d.extended;}),
      docs.end());
  }
  return docs;
}

void registerLeaves(BT::BehaviorTreeFactory & f, Runtime & rt)
{
  auto r = std::ref(rt);
  f.registerNodeType<LocateObjects>("LocateObjects", r);
  f.registerNodeType<HasNextCube>("HasNextCube", r);
  f.registerNodeType<NextCube>("NextCube", r);
  f.registerNodeType<Home>("Home", r);
  f.registerNodeType<Approach>("Approach", r);
  f.registerNodeType<Grasp>("Grasp", r);
  f.registerNodeType<Carry>("Carry", r);
  f.registerNodeType<PlaceAt>("PlaceAt", r);
  f.registerNodeType<ReplaySegment>("ReplaySegment", r);
  f.registerNodeType<MarkDone>("MarkDone", r);
  f.registerNodeType<RecordFailure>("RecordFailure", r);
  if (!rt.extended) return;
  f.registerNodeType<BoxPose>("BoxPose", r);
  f.registerNodeType<MoveVia>("MoveVia", r);
  f.registerNodeType<AreaClear>("AreaClear", r);
  f.registerNodeType<PauseUnlessClear>("PauseUnlessClear", r);
}
}  // namespace bt_executor
