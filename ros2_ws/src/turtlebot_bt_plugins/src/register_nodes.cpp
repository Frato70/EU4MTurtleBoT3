#include "behaviortree_cpp/bt_factory.h"
#include "turtlebot_bt_plugins/is_corridor_blocked_ahead.hpp"
#include "turtlebot_bt_plugins/wait_for_dynamic_door.hpp"

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<turtlebot_bt_plugins::WaitForDynamicDoor>("WaitForDynamicDoor");
  factory.registerNodeType<turtlebot_bt_plugins::IsCorridorBlockedAhead>("IsCorridorBlockedAhead");
}
