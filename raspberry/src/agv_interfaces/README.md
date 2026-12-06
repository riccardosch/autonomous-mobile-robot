# agv_interfaces

The actions the mission ([agv_mission](../agv_mission/)) uses to run the robot's skills. An action is a long request with progress and a result, like Nav2's `navigate_to_pose`: the mission sends a goal, the skill reports feedback while it works, and a result at the end; the goal can be cancelled.

| Action | Served by | Does |
|---|---|---|
| [Explore](action/Explore.action) | `agv_explore/explorer` on `/explore` | explores the reachable space and saves the 2D map |

Try one by hand:
```bash
ros2 action send_goal /explore agv_interfaces/action/Explore "{map_name: casa}" --feedback
```
