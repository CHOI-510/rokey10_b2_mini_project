# FSM — partition environment v2
```mermaid
flowchart TD
    I[IDLE] -->|start| O[Check sensor observations]
    O -->|stable local + clear aisle| L[LOCAL_FOLLOW]
    O -->|stable global or local across wall| G[GLOBAL_APPROACH]
    G -->|wall-safe stand-off / Nav2| O
    L -->|distance + line of sight| H[HOLD_DISTANCE]
    H -->|target moves| O
    O -->|positive invalid or unstable| V[VERIFY_TARGET / HOLD]
    O -->|local negative and no usable target| X[TARGET_LOST if seen before]
    X --> P[SEARCH_PLAN]
    P --> W[SEARCH_WAYPOINT]
    W -->|action terminal success| S[SEARCH_SCAN]
    S -->|dwell + new local negative frames| W
    W -->|action failure| W
    S -->|fresh positive| V
    W -->|fresh positive| V
    V -->|stable| O
    W -->|limit| E[SEARCH_EXHAUSTED]
    S -->|limit| E
    E -->|target reappears| O
    O -->|stale / map missing / TF / no approach| Z[WAIT_SENSOR / WAIT_MAP / WAIT_NAV / WAIT_APPROACH]
    Z -->|ready| O
```
Operator STOP / fault override all phases. Mode grant is separate: mission state describes desired
action; ControlState actual mode waits for cancel result, gate HOLD settle, and accepted goal.
Do not infer moving from state alone. Search does not publish a separate velocity stream.

| Scenario | Initial conditions | Expected state/mode |
|---|---|---|
| Initial local visible | clear corridor, valid map/TF/distance | VERIFY_TARGET→LOCAL_FOLLOW / FOLLOW |
| Wall behind target, webcam visible | map position valid, local negative | GLOBAL_APPROACH / NAV2 |
| Local detection above partition, blocked corridor | local metric + map TF | GLOBAL_APPROACH / NAV2, not direct FOLLOW |
| Initial both not seen | local fresh negative, verified map and points | SEARCH_PLAN→SEARCH_WAYPOINT→SEARCH_SCAN |
| Initial no map or invalid point | no validated map/points | WAIT_MAP or SEARCH_EXHAUSTED / HOLD |
| During tracking lost | previous observation history, local negative | TARGET_LOST→SEARCH_PLAN→WAYPOINT |
| Scan recovers | stable metric observation | cancel active search, wait terminal, NAV2 or FOLLOW |
| No new local frames at scan | local stale, or no new frames since arrival | WAIT_SENSOR/HOLD or SEARCH_SCAN/HOLD |
| Positive but invalid metric | e.g. depth unavailable | VERIFY_TARGET/HOLD (unless other source valid) |
| Search exhausted or timed out | finite scan list / deadline | SEARCH_EXHAUSTED/HOLD |
| Valid new target | exhausted or HOLD_DISTANCE | resume approach/follow |

### Tracking library and control boundary
mini_control calls mini_tracking.ctrv.MotionHistory and mini_tracking.search_strategy.make_plan in-process. The tracking package is a pure algorithm library, not an ROS node. SearchManager retains lifecycle/tags/dwell and FSM retains goal ownership. Existing ROS interfaces and launch roles are unchanged. See ../mini_tracking/README.md for Python API.

### Map and search
StaticGrid uses origin pose, resolution and data; unknown/outside/occupied blocked. It checks
inflated cell candidates, four-connected reachability/path distance, line of sight. Nav2 is
still actual path planner; static check is not certified safety and depends on clearance and map.
Map target approach ring selects free and reachable standoff with clear line to target. Raw Euclidean
close distance across wall is insufficient. Local direct follower permitted only if map aisle clear.
Waypoints are validated by B with Nav2 and A with camera visibility. Prefer verified blind spots
when webcam healthy negative; unknown next, visible last. CTRV prediction used inside priority
group as ranking hypothesis; no history → path distance. Real list empty until SLAM. Scans use
per-waypoint fixed yaw/heading list, dwell and count of distinct local negative post-arrival frames.
No direct unvalidated predicted target. Late search result guarded by unique generation/index tag.

### Synthetic test layout
Fake partition has exterior walls, connected L-shaped peninsula, left robot, right RC car.
This is NOT measured layout. Fake camera local detection uses FOV + range + static ray,
global detection uses synthetic visible/blind patches. Fake action follows static map paths,
not straight through wall. ROS runtime still needs verification.

### Scope
No extra dynamic obstacle avoidance, map is static, collision avoidance via Nav2 default safety
and controlled testing. Real metric local detector, calibration, hardware topic/TF types remain
team implementation/validation. No physical results manufactured.
