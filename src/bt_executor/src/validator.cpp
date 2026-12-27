#include "validator.hpp"

#include <tinyxml2.h>

#include <algorithm>
#include <functional>
#include <set>

namespace bt_executor
{
namespace
{
using std::string;
using tinyxml2::XMLElement;

struct StdDoc { string name, doc; int min_children, max_children; bool extended = false; };
// Script-like nodes, Loop*/Skip*/Wait* (need script values) and TryCatch/Finally (they would start
// skills while the run is being cancelled) are left out on purpose.
std::vector<StdDoc> standardNodes(bool extended)
{
  std::vector<StdDoc> v = {
    {"Sequence", "run children in order, stop at the first FAILURE", 1, 99},
    {"SequenceWithMemory", "like Sequence, but a retry resumes at the failed child", 1, 99},
    {"AsyncSequence", "like Sequence", 1, 99},
    {"Fallback", "try children in order until one succeeds", 1, 99},
    {"AsyncFallback", "like Fallback", 1, 99},
    {"ReactiveSequence", "re-checks earlier children every tick", 1, 99},
    {"ReactiveFallback", "re-checks earlier children every tick", 1, 99},
    {"Parallel", "only one child may contain arm nodes", 1, 99},
    {"ParallelAll", "only one child may contain arm nodes", 1, 99},
    {"IfThenElse", "children: condition, then, [else]", 2, 3},
    {"WhileDoElse", "children: condition, do, [else]", 2, 3},
    {"Switch2", "", 3, 3}, {"Switch3", "", 4, 4}, {"Switch4", "", 5, 5},
    {"Switch5", "", 6, 6}, {"Switch6", "", 7, 7},
    {"Inverter", "swap SUCCESS and FAILURE", 1, 1},
    {"ForceSuccess", "always SUCCESS once the child ends", 1, 1},
    {"ForceFailure", "always FAILURE once the child ends", 1, 1},
    {"Repeat", "repeat while the child succeeds, num_cycles times (-1 = no limit)", 1, 1},
    {"RetryUntilSuccessful", "retry while the child fails, num_attempts times (-1 = no limit)", 1,
      1},
    {"KeepRunningUntilFailure", "repeat the child until it fails, then return FAILURE", 1, 1},
    {"Timeout", "halt the child after msec", 1, 1},
    {"Delay", "wait delay_msec, then run the child", 1, 1},
    {"RunOnce", "run the child only the first time", 1, 1},
    {"SubTree", "run another BehaviorTree by ID; pass variables as key=\"{key}\" or "
      "_autoremap=\"true\"", 0, 0},
    {"AlwaysSuccess", "", 0, 0}, {"AlwaysFailure", "", 0, 0}, {"Sleep", "wait msec", 0, 0},
    {"PauseUnlessClear", "runs its child; during an intrusion it stops the arm at once wherever the "
      "child is, holds still, and goes on with the interrupted step when the area is clear again. A "
      "ReactiveSequence with AreaClear would instead cancel the child and start it from the beginning", 1,
      1, true},
  };
  if (!extended) {
    v.erase(std::remove_if(v.begin(), v.end(), [](const auto & d) {return d.extended;}), v.end());
  }
  return v;
}

string lower(string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {return std::tolower(c);});
  return s;
}

size_t distance(const string & a, const string & b)
{
  std::vector<size_t> row(b.size() + 1);
  for (size_t j = 0; j <= b.size(); ++j) row[j] = j;
  for (size_t i = 1; i <= a.size(); ++i) {
    size_t diag = row[0];
    row[0] = i;
    for (size_t j = 1; j <= b.size(); ++j) {
      const size_t up = row[j];
      row[j] = std::min({row[j] + 1, row[j - 1] + 1, diag + (a[i - 1] != b[j - 1])});
      diag = up;
    }
  }
  return row[b.size()];
}

template<typename C> string join(const C & c)
{
  string s;
  for (const auto & x : c) s += (s.empty() ? "" : ", ") + string(x);
  return s;
}

// "{key}" -> key, "" if it is a literal
string pointerKey(const string & port, const string & value)
{
  if (value.size() < 3 || value.front() != '{' || value.back() != '}') return "";
  const string k = value.substr(1, value.size() - 2);
  return k == "=" ? port : k;
}

struct TreeInfo
{
  const XMLElement * el;
  std::map<string, std::set<string>> writes;                         // key -> types
  struct Read { string where, key, type; };
  std::vector<Read> reads;
  std::set<string> subtrees;
};

class Checker
{
public:
  Checker(const BT::BehaviorTreeFactory & f, bool extended)
  : factory_(f), extended_(extended), docs_(standardNodes(extended))
  {
    for (const auto & d : leafDocs(extended)) {
      leaves_.insert(d.name);
      allowed_.push_back(d.name);
      if (d.uses_arm) arm_.insert(d.name);
    }
    for (const auto & d : docs_) {
      std_[d.name] = &d;
      allowed_.push_back(d.name);
    }
  }

  std::vector<string> run(const string & xml)
  {
    if (xml.size() > 200000) return {"The tree is too large (limit 200000 characters)."};
    tinyxml2::XMLDocument doc;
    if (doc.Parse(xml.c_str(), xml.size()) != tinyxml2::XML_SUCCESS) {
      return {"Malformed XML near line " + std::to_string(doc.ErrorLineNum()) + ": " +
        doc.ErrorStr() + ". Send one complete XML document with every tag closed."};
    }
    const XMLElement * root = doc.RootElement();
    if (!root || string(root->Name()) != "root") {
      return {"The outermost element must be <root BTCPP_format=\"4\">, containing <BehaviorTree "
        "ID=\"...\"> elements."};
    }
    if (string(attr(root, "BTCPP_format")) != "4") {
      error(root, "add BTCPP_format=\"4\" to <root>");
    }
    std::vector<const XMLElement *> order;
    for (auto e = root->FirstChildElement(); e; e = e->NextSiblingElement()) {
      const string tag = e->Name();
      if (tag == "include") {
        error(e, "<include> is not allowed; put every BehaviorTree in this one document");
      } else if (tag == "BehaviorTree") {
        const string id = attr(e, "ID");
        if (id.empty()) {
          error(e, "<BehaviorTree> needs an ID attribute");
        } else if (!trees_.emplace(id, TreeInfo{e, {}, {}, {}}).second) {
          error(e, "two BehaviorTrees have the ID '" + id + "'");
        } else {
          order.push_back(e);
        }
      } else if (tag != "TreeNodesModel") {
        error(e, "<" + tag + "> is not allowed directly under <root>; put nodes inside a "
          "<BehaviorTree ID=\"...\">");
      }
    }
    if (order.empty()) {
      if (errors_.empty()) errors_.push_back("<root> contains no <BehaviorTree ID=\"...\">.");
      return errors_;
    }
    string main = attr(root, "main_tree_to_execute");
    if (main.empty() && trees_.size() > 1) {
      error(root, "there are several BehaviorTrees; name the one to run with "
        "main_tree_to_execute=\"...\" on <root>");
    }
    if (main.empty()) main = attr(order.front(), "ID");
    if (!trees_.count(main)) error(root, "main_tree_to_execute names unknown tree '" + main + "'");

    for (auto e : order) {
      TreeInfo & info = trees_.at(attr(e, "ID"));
      int n = 0;
      for (auto c = e->FirstChildElement(); c; c = c->NextSiblingElement(), ++n) visit(c, info);
      if (n != 1) {
        error(e, "<BehaviorTree> must have exactly one child, found " + std::to_string(n) +
          "; wrap them in a <Sequence>");
      }
    }
    if (recursive()) return errors_;
    for (auto e : order) checkParallel(e);
    checkData();
    if (trees_.count(main) && !contains(trees_.at(main).el, {"LocateObjects"})) {
      errors_.push_back("The tree never runs LocateObjects. A run only succeeds when a final "
        "LocateObjects finds no cubes on the table.");
    }
    return errors_;
  }

private:
  static const char * attr(const XMLElement * e, const char * name)
  {
    const char * v = e->Attribute(name);
    return v ? v : "";
  }

  void error(const XMLElement * e, const string & msg)
  {
    errors_.push_back("Line " + std::to_string(e->GetLineNum()) + ": " + msg + ".");
  }

  // Resolves <Action ID="Home"/> to Home.
  static string nodeId(const XMLElement * e)
  {
    const string tag = e->Name();
    if (tag == "Action" || tag == "Condition" || tag == "Control" || tag == "Decorator") {
      return attr(e, "ID");
    }
    return tag;
  }

  void visit(const XMLElement * e, TreeInfo & info)
  {
    const string id = nodeId(e);
    int n = 0;
    for (auto c = e->FirstChildElement(); c; c = c->NextSiblingElement(), ++n) visit(c, info);
    if (id == "Script" || id == "ScriptCondition" || id == "Precondition") {
      return error(e, "<" + id + "> is not allowed: scripts are disabled. Use the leaf nodes and "
               "control nodes instead");
    }
    if (id == "include") return error(e, "<include> is not allowed");
    const bool leaf = leaves_.count(id);
    if (!leaf && !std_.count(id)) {
      string best;
      size_t d = 4;
      for (const auto & a : allowed_) {
        const size_t x = distance(lower(id), lower(a));
        if (x < d) {d = x; best = a;}
      }
      return error(e, "unknown node <" + id + ">" +
               (best.empty() ? "" : ", did you mean <" + best + ">?") + " Allowed nodes: " +
               join(allowed_));
    }
    const int lo = leaf ? 0 : std_.at(id)->min_children, hi = leaf ? 0 : std_.at(id)->max_children;
    if (n < lo || n > hi) {
      string want = lo == hi ? "exactly " + std::to_string(lo) :
        hi == 99 ? "at least " + std::to_string(lo) :
        std::to_string(lo) + " to " + std::to_string(hi);
      error(e, "<" + id + "> must have " + want + " children, found " + std::to_string(n) +
        (hi == 1 && n > 1 ? "; wrap them in a <Sequence>" : ""));
    }
    if (id == "SubTree") return visitSubTree(e, info);
    visitPorts(e, id, info);
  }

  void visitSubTree(const XMLElement * e, TreeInfo & info)
  {
    const string id = attr(e, "ID");
    if (!trees_.count(id)) {
      return error(e, "<SubTree> refers to unknown BehaviorTree ID '" + id + "'");
    }
    info.subtrees.insert(id);
    for (auto a = e->FirstAttribute(); a; a = a->Next()) {
      if (a->Name()[0] == '_' && string(a->Name()) != "_autoremap") scriptAttr(e, a->Name());
    }
  }

  void scriptAttr(const XMLElement * e, const string & name)
  {
    error(e, "attribute " + name + " is not allowed: scripts, pre- and postconditions are "
      "disabled");
  }

  void visitPorts(const XMLElement * e, const string & id, TreeInfo & info)
  {
    const auto & ports = factory_.manifests().at(id).ports;
    std::set<string> known;
    for (const auto & [p, _] : ports) if (extended_ || !isExtendedPort(id, p)) known.insert(p);
    for (auto a = e->FirstAttribute(); a; a = a->Next()) {
      const string p = a->Name(), v = a->Value();
      if (p == "name" || p == "ID" || p == "_description") continue;
      if (p[0] == '_') {scriptAttr(e, p); continue;}
      const auto it = ports.find(p);
      if (it == ports.end() || !known.count(p)) {
        error(e, "<" + id + "> has no port '" + p + "'. Its ports: " +
          (known.empty() ? "none" : join(known)));
        continue;
      }
      const auto & port = it->second;
      const string key = pointerKey(p, v), where = "Line " + std::to_string(e->GetLineNum()) +
        ": <" + id + "> port '" + p + "'";
      if (port.direction() == BT::PortDirection::OUTPUT) {
        if (key.empty()) {
          error(e, "output port '" + p + "' of <" + id + "> must name a variable, like " + p +
            "=\"{" + p + "}\"");
        } else {
          info.writes[key].insert(port.typeName());
        }
      } else if (!key.empty()) {
        info.reads.push_back({where, key, port.typeName()});
      } else if (v.empty() && port.defaultValue().empty()) {
        error(e, "port '" + p + "' of <" + id + "> is empty");
      } else {
        checkLiteral(e, id, p, v, port);
      }
    }
    for (const auto & [p, port] : ports) {
      if (e->Attribute(p.c_str()) || !port.defaultValue().empty()) continue;
      error(e, "<" + id + "> is missing required port '" + p + "'" +
        (port.description().empty() ? "" : " (" + port.description() + ")") +
        (id == "ReplaySegment" && e->Attribute("name") ?
        ". 'name' is only a label; use recording=\"" + string(attr(e, "name")) + "\"" : ""));
    }
  }

  void checkLiteral(const XMLElement * e, const string & id, const string & p, const string & v,
    const BT::PortInfo & port)
  {
    string why;
    try {
      (void)port.parseString(v);
      if ((p == "num_attempts" || p == "num_cycles") && std::stoi(v) != -1 && std::stoi(v) < 1) {
        why = "must be -1 or at least 1";
      }
      if ((p == "recording" || p == "record_as") &&
        !std::all_of(v.begin(), v.end(), [](unsigned char c) {
          return std::isalnum(c) || c == '_' || c == '-';
        }))
      {
        why = "may only use letters, digits, _ and -";
      }
    } catch (const std::exception & ex) {
      why = ex.what();
    }
    if (!why.empty()) {
      error(e, "bad value \"" + v + "\" for port '" + p + "' of <" + id + ">: " + why +
        (v.find('{') == string::npos && port.typeName().find("CubePose") != string::npos ?
        ". Variables are written {like_this}" : ""));
    }
  }

  // A SubTree that contains itself would never finish loading.
  bool recursive()
  {
    std::set<string> open, closed;
    std::function<bool(const string &)> walk = [&](const string & id) {
        if (closed.count(id)) return false;
        if (!open.insert(id).second) {
          errors_.push_back("BehaviorTree '" + id + "' contains itself through SubTree. Use "
            "Repeat, RetryUntilSuccessful or KeepRunningUntilFailure to loop.");
          return true;
        }
        for (const auto & s : trees_.at(id).subtrees) if (walk(s)) return true;
        open.erase(id);
        closed.insert(id);
        return false;
      };
    for (const auto & [id, _] : trees_) if (walk(id)) return true;
    return false;
  }

  bool contains(const XMLElement * e, const std::set<string> & ids) const
  {
    const string id = nodeId(e);
    if (ids.count(id)) return true;
    if (id == "SubTree") {
      const auto it = trees_.find(attr(e, "ID"));
      return it != trees_.end() && contains(it->second.el, ids);
    }
    for (auto c = e->FirstChildElement(); c; c = c->NextSiblingElement()) {
      if (contains(c, ids)) return true;
    }
    return false;
  }

  void checkParallel(const XMLElement * e)
  {
    const string id = nodeId(e);
    int arm = 0;
    for (auto c = e->FirstChildElement(); c; c = c->NextSiblingElement()) {
      checkParallel(c);
      arm += contains(c, arm_);
    }
    if (arm > 1 && (id == "Parallel" || id == "ParallelAll" || id == "ReactiveSequence" ||
      id == "ReactiveFallback"))
    {
      error(e, "<" + id + "> has " + std::to_string(arm) + " children that use the arm, but only "
        "one arm action can run at a time. Use <Sequence> or <Fallback>");
    }
  }

  // Every variable that is read must be written somewhere, with the right type.
  void checkData()
  {
    const bool subtrees = trees_.size() > 1;  // then variables may be remapped: check loosely
    std::map<string, std::set<string>> all;
    for (const auto & [_, t] : trees_) {
      for (const auto & [k, types] : t.writes) all[k].insert(types.begin(), types.end());
    }
    for (const auto & [_, t] : trees_) {
      if (subtrees) break;
      for (const auto & r : t.reads) {
        const auto it = all.find(r.key);
        if (it == all.end()) {
          std::set<string> have;
          for (const auto & [k, __] : all) have.insert("{" + k + "}");
          errors_.push_back(r.where + " reads {" + r.key + "}, which no node writes. Variables "
            "that are written: " + (have.empty() ? "none" : join(have)) + ".");
        } else if (!it->second.count(r.type)) {
          errors_.push_back(r.where + " reads {" + r.key + "}, which has a different type (cube "
            "names, poses and numbers are not interchangeable).");
        }
      }
    }
  }

  const BT::BehaviorTreeFactory & factory_;
  const bool extended_;
  const std::vector<StdDoc> docs_;
  std::set<string> leaves_, arm_;
  std::map<string, const StdDoc *> std_;
  std::vector<string> allowed_, errors_;
  std::map<string, TreeInfo> trees_;
};
}  // namespace

std::vector<std::string> validateTree(const std::string & xml, Runtime & rt)
{
  BT::BehaviorTreeFactory factory;
  registerLeaves(factory, rt);
  auto errors = Checker(factory, rt.extended).run(xml);
  if (errors.empty()) {
    try {
      auto tree = factory.createTreeFromText(xml);  // the library's own checks
    } catch (const std::exception & e) {
      errors.push_back(std::string("BehaviorTree.CPP rejected the tree: ") + e.what());
    }
  }
  return errors;
}

json describeNodes(Runtime & rt, const std::string & example)
{
  BT::BehaviorTreeFactory factory;
  registerLeaves(factory, rt);
  auto ports = [&](const string & id) {
      json out = json::array();
      for (const auto & [name, p] : factory.manifests().at(id).ports) {
        if (name[0] == '_' || (!rt.extended && isExtendedPort(id, name))) continue;
        const auto t = p.typeName();
        json j{{"name", name},
          {"direction", p.direction() == BT::PortDirection::OUTPUT ? "output" : "input"},
          {"type", t.find("CubePose") != string::npos ? "pose" : t == "std::string" ? "string" : t},
          {"required", p.defaultValue().empty()}};
        if (!p.description().empty()) j["doc"] = p.description();
        if (!p.defaultValue().empty()) j["default"] = p.defaultValueString();
        out.push_back(j);
      }
      return out;
    };
  json leaves = json::array(), standard = json::array();
  for (const auto & d : leafDocs(rt.extended)) {
    leaves.push_back({{"name", d.name}, {"doc", d.doc}, {"ports", ports(d.name)}});
  }
  for (const auto & d : standardNodes(rt.extended)) {
    json j{{"name", d.name}};
    if (!d.doc.empty()) j["doc"] = d.doc;
    if (auto p = ports(d.name); !p.empty()) j["ports"] = p;
    standard.push_back(j);
  }
  return {{"nodes", leaves}, {"standard_nodes", standard},
    {"rules", {
      "BehaviorTree.CPP v4 XML: <root BTCPP_format=\"4\"> with <BehaviorTree ID=\"...\"> holding "
      "exactly one child.",
      "Variables are written {like_this}. NextCube and LocateObjects write them, other nodes read "
      "them.",
      "The attribute 'name' is only a label.",
      "The run succeeds only if the last LocateObjects found no cubes, so look again after "
      "working through the queue.",
      "Looks are capped (4 by default). Never look inside the per-cube loop.",
      "One failed cube must not end the run: catch it, RecordFailure, go on to the next cube.",
      "Not allowed: Script, ScriptCondition, Precondition, include, attributes starting with _ "
      "(except _autoremap on SubTree)."}},
    {"example_tree", example}};
}
}  // namespace bt_executor
