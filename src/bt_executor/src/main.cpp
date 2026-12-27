// /bt/execute, /bt/validate and /bt/describe.
#include <csignal>
#include <fstream>
#include <sstream>
#include <thread>

#include <agentic_bt_interfaces/action/execute_tree.hpp>
#include <agentic_bt_interfaces/srv/describe_nodes.hpp>
#include <agentic_bt_interfaces/srv/validate_tree.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/loggers/abstract_logger.h>

#include "validator.hpp"

namespace bt_executor
{
using ExecuteTree = agentic_bt_interfaces::action::ExecuteTree;
using ValidateTree = agentic_bt_interfaces::srv::ValidateTree;
using DescribeNodes = agentic_bt_interfaces::srv::DescribeNodes;
using GoalHandle = rclcpp_action::ServerGoalHandle<ExecuteTree>;

class EventLogger : public BT::StatusChangeLogger
{
public:
  EventLogger(BT::Tree & tree, Runtime & rt, std::shared_ptr<GoalHandle> gh) : rt_(rt), gh_(gh)
  {
    addPaths(tree.rootNode(), "", 1);
    enableTransitionToIdle(true);
    subscribeToTreeChanges(tree.rootNode());
  }
  ~EventLogger() override {unsubscribeFromTreeChanges();}

  void callback(BT::Duration, const BT::TreeNode & n, BT::NodeStatus from,
    BT::NodeStatus to) override
  {
    json e{{"node", n.registrationName()}, {"name", n.name()}, {"from", BT::toStr(from)},
      {"to", BT::toStr(to)}, {"uid", n.UID()}, {"path", paths_.at(n.UID())}};
    // Details belong to the entry in which the leaf ends, not to its later reset to IDLE.
    const bool ends = to == BT::NodeStatus::SUCCESS || to == BT::NodeStatus::FAILURE ||
      (from == BT::NodeStatus::RUNNING && to == BT::NodeStatus::IDLE);
    if (const auto * d = dynamic_cast<const EventDetails *>(&n); d && ends) e.update(d->details);
    rt_.event(e);
    if (to != BT::NodeStatus::IDLE) {
      auto fb = std::make_shared<ExecuteTree::Feedback>();
      fb->node = n.name();
      fb->status = BT::toStr(to);
      gh_->publish_feedback(fb);
    }
  }
  void flush() override {}

private:
  // "Sequence[1]/Fallback[3]/...": node type and its position (from 1) among all children of its
  // parent, starting inside the main BehaviorTree. The child of a SubTree is the first node of the
  // tree it runs. TreeNode::fullPath() is not used because it leaves out the ancestors.
  void addPaths(const BT::TreeNode * n, const std::string & prefix, size_t position)
  {
    const auto path = prefix + n->registrationName() + "[" + std::to_string(position) + "]";
    paths_[n->UID()] = path;
    if (const auto * c = dynamic_cast<const BT::ControlNode *>(n)) {
      for (size_t i = 0; i < c->childrenCount(); ++i) addPaths(c->child(i), path + "/", i + 1);
    } else if (const auto * d = dynamic_cast<const BT::DecoratorNode *>(n); d && d->child()) {
      addPaths(d->child(), path + "/", 1);
    }
  }

  Runtime & rt_;
  std::shared_ptr<GoalHandle> gh_;
  std::map<uint16_t, std::string> paths_;
};

class ExecutorNode : public rclcpp::Node
{
public:
  ExecutorNode() : Node("bt_executor")
  {
    const auto ns = declare_parameter<std::string>("skills_ns", "/skills");
    const auto locate = declare_parameter<std::string>("locate_service", "/agent/locate");
    const auto period = declare_parameter<int>("tick_period_ms", 10);
    period_ = std::chrono::milliseconds(std::max<int>(1, period));
    const auto extended = declare_parameter<bool>("extended_nodes", false);
    rt_ = std::make_unique<Runtime>(*this, ns, locate, extended);

    std::ifstream f(ament_index_cpp::get_package_share_directory("bt_executor") +
      "/trees/clear_table.xml");
    std::stringstream example;
    example << f.rdbuf();
    description_ = describeNodes(*rt_, example.str()).dump();

    validate_ = create_service<ValidateTree>("/bt/validate",
        [this](ValidateTree::Request::SharedPtr q, ValidateTree::Response::SharedPtr r) {
          r->errors = validateTree(q->tree_xml, *rt_);
          r->valid = r->errors.empty();
        });
    describe_ = create_service<DescribeNodes>("/bt/describe",
        [this](DescribeNodes::Request::SharedPtr, DescribeNodes::Response::SharedPtr r) {
          r->nodes_json = description_;
        });
    server_ = rclcpp_action::create_server<ExecuteTree>(this, "/bt/execute",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ExecuteTree::Goal>) {
          if (stop_ || running_.exchange(true)) {
            RCLCPP_WARN(get_logger(), "goal rejected: a tree is already running");
            return rclcpp_action::GoalResponse::REJECT;
          }
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
        [this](std::shared_ptr<GoalHandle> gh) {
          if (worker_.joinable()) worker_.join();
          worker_ = std::thread([this, gh] {run(gh); running_ = false;});
        });
    RCLCPP_INFO(get_logger(), "ready");
  }

  ~ExecutorNode() override {if (worker_.joinable()) worker_.join();}
  void requestStop() {stop_ = true;}
  bool running() const {return running_;}

private:
  void finish(const std::shared_ptr<GoalHandle> & gh, bool success, const std::string & code,
    json summary)
  {
    summary.update({{"node", "_run"}, {"name", "result"}, {"from", "RUNNING"},
        {"to", success ? "SUCCESS" : "FAILURE"}, {"success", success}, {"failure_code", code}});
    rt_->event(summary);
    RCLCPP_INFO(get_logger(), "run ended: %s", summary.dump().c_str());
    auto r = std::make_shared<ExecuteTree::Result>();
    r->success = success;
    r->failure_code = code;
    r->events_json = rt_->takeEvents().dump(-1, ' ', false, json::error_handler_t::replace);
    if (gh->is_canceling()) gh->canceled(r);
    else if (success) gh->succeed(r);
    else gh->abort(r);
  }

  void run(const std::shared_ptr<GoalHandle> & gh)
  {
    const auto goal = gh->get_goal();
    try {
      rt_->beginRun(parseLimits(goal->context_json));
    } catch (const std::exception & e) {
      rt_->beginRun({});
      return finish(gh, false, "bad_context", {{"message", e.what()}});
    }
    if (auto errors = validateTree(goal->tree_xml, *rt_); !errors.empty()) {
      return finish(gh, false, "invalid_tree", {{"message", "see errors"}, {"errors", errors}});
    }

    BT::BehaviorTreeFactory factory;
    registerLeaves(factory, *rt_);
    auto tree = factory.createTreeFromText(goal->tree_xml);
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    const auto start = SteadyClock::now();
    bool canceled = false;
    {
      EventLogger logger(tree, *rt_, gh);
      try {
        while (true) {
          rt_->poll();
          canceled = stop_ || gh->is_canceling();
          if (canceled) break;
          // tickExactlyOnce: tickOnce would never return for a loop over instant nodes.
          status = tree.tickExactlyOnce();
          if (rt_->aborted() || status != BT::NodeStatus::RUNNING) break;
          const auto & l = rt_->limits;
          if (SteadyClock::now() - start > std::chrono::duration<double>(l.max_duration_s)) {
            rt_->abort("time_limit", "the run took longer than max_duration_s");
            break;
          }
          if (rt_->idleSeconds() > l.max_idle_s) {
            rt_->abort("no_progress", "the tree keeps ticking without starting a skill or a look");
            break;
          }
          std::this_thread::sleep_for(period_);
        }
      } catch (const std::exception & e) {
        rt_->abort("tree_exception", e.what());
      }
      rt_->abort("run_over", "");  // no-op if aborted; blocks new skills while halting
      try {
        tree.haltTree();
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "halting: %s", e.what());
      }
    }
    // Do not report the end of the run while the arm may still be moving.
    rt_->cancelCalls();
    const auto halt_start = SteadyClock::now();
    while (!rt_->callsDone() && SteadyClock::now() - halt_start <
      std::chrono::duration<double>(rt_->limits.cancel_grace_s))
    {
      rt_->poll();
      std::this_thread::sleep_for(period_);
    }

    auto [code, message] = rt_->abortReason();
    bool success = false;
    if (canceled) {
      code = "canceled";
      message = "cancelled by the client or by shutdown";
    } else if (code == "run_over") {
      // What counts is the last look, not the status of the root node.
      code.clear();
      success = rt_->clean_look;
      if (!success) {
        if (status == BT::NodeStatus::FAILURE) {
          code = rt_->last_failure.empty() ? "tree_failed" : rt_->last_failure;
        } else {
          code = rt_->last_look_cubes > 0 ? "cubes_remaining" : "not_verified";
          message = "the tree ended without a final look that found no cubes";
        }
      }
    }
    finish(gh, success, code, {{"message", message}, {"tree_status", BT::toStr(status)},
        {"looks", rt_->looks}, {"skill_calls", rt_->skill_calls}, {"done", rt_->done},
        {"failed", rt_->failed}, {"stopped", rt_->callsDone()}});
  }

  std::unique_ptr<Runtime> rt_;
  std::chrono::milliseconds period_;
  std::string description_;
  std::atomic<bool> running_{false}, stop_{false};
  std::thread worker_;
  rclcpp::Service<ValidateTree>::SharedPtr validate_;
  rclcpp::Service<DescribeNodes>::SharedPtr describe_;
  rclcpp_action::Server<ExecuteTree>::SharedPtr server_;
};
}  // namespace bt_executor

namespace
{
std::atomic<bool> g_stop{false};
}

int main(int argc, char ** argv)
{
  // Own signal handling: on Ctrl-C the running skill is cancelled before ROS goes down.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) {g_stop = true;});
  std::signal(SIGTERM, [](int) {g_stop = true;});
  {
    auto node = std::make_shared<bt_executor::ExecutorNode>();
    rclcpp::executors::SingleThreadedExecutor ex;
    ex.add_node(node);
    while (!g_stop && rclcpp::ok()) ex.spin_once(std::chrono::milliseconds(100));
    node->requestStop();
    while (node->running() && rclcpp::ok()) ex.spin_once(std::chrono::milliseconds(50));
  }
  rclcpp::shutdown();
}
