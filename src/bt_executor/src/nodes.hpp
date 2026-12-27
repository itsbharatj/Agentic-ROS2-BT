// The leaf nodes available to a tree.
#pragma once
#include <behaviortree_cpp/bt_factory.h>

#include "runtime.hpp"

namespace BT
{
template<> bt_executor::CubePose convertFromString(StringView str);
}

namespace bt_executor
{
struct LeafDoc { std::string name, doc; bool uses_arm; bool extended = false; };
std::vector<LeafDoc> leafDocs(bool extended);
// Ports and nodes that only exist in the extended set.
bool isExtendedPort(const std::string & node, const std::string & port);
void registerLeaves(BT::BehaviorTreeFactory & factory, Runtime & rt);

// Leaves expose what happened in their last tick; it is merged into their status-change event.
struct EventDetails
{
  virtual ~EventDetails() = default;
  json details = json::object();
};
}  // namespace bt_executor
