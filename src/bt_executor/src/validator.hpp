// Checks a tree before it runs. Messages are written for the LLM that wrote the tree.
#pragma once
#include <string>
#include <vector>

#include "nodes.hpp"

namespace bt_executor
{
std::vector<std::string> validateTree(const std::string & xml, Runtime & rt);
json describeNodes(Runtime & rt, const std::string & example_tree);
}
