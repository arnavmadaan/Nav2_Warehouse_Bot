#include "amr_bt_nodes/forget_blocked_memory.hpp"
#include "amr_bt_nodes/goal_impossible.hpp"
#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<amr_bt_nodes::GoalImpossible>("GoalImpossible");
  factory.registerNodeType<amr_bt_nodes::ForgetBlockedMemory>("ForgetBlockedMemory");
}
