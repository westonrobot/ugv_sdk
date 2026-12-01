# TODO

## Bugs

- [ ] Guard the V1 lateral command against a zero `max_lateral`. `include/ugv_sdk/details/protocol_v1/protocol_v1_parser.hpp:53` divides by `max_lateral`, which is `0.0` for Bunker, Scout V2 and Hunter V1. `src/protocol_v1/agilex_msg_parser_v1.c:111-112` then casts the resulting NaN to `int8_t`, which is undefined behaviour. Found by code reading; not observed on the wire.
- [ ] Give `include/ugv_sdk/mobile_robot/hunter_robot.hpp:11` its own header guard; it reuses `SCOUT_ROBOT_HPP`. Verified: a file that includes `scout_robot.hpp` then `hunter_robot.hpp` fails with "'HunterRobot' is not a member of 'westonrobot'".
- [ ] Assign angular velocity in the side-slip branch of `RangerMiniV1Base::GetRobotState()` (`include/ugv_sdk/details/robot_base/ranger_base.hpp:194`). The statement `state.motion_state.angular_velocity;` has no effect, so the field returns indeterminate memory. Found by `-Wunused-value`; the intended sign is unknown.
- [ ] Value-initialize `core_state_msgs_` and `actuator_state_msgs_` in `include/ugv_sdk/details/robot_base/agilex_base.hpp`. Reads before the first frame return indeterminate memory, the defect fixed for the common sensor group in 1c5b66e. Found by code reading.
- [~] Fix the stale `HunterV1CommandTest.MotionAngularCommandTest` (PR #68). It reproduces example 2 of `docs/protocol_v1/HUNTER用户手册.pdf` (table 3.3 notes) but commands 2.55 as radians, written when the limit was in degrees.
- [~] Make CI build and run the unit tests (PR #68). `.github/workflows/standalone-ci.yml:20` passes `-DBUILD_TESTS=ON`, but the option is `BUILD_TESTING` (`CMakeLists.txt:11`), and no step runs `utests`. Verified by reading both files.
- [~] Make the ROS CI jobs build the commit under test (PR #68). `.github/workflows/ros-ci.yml:28,45,62` run `git clone` of the default branch, so a pull request's ROS jobs build `main`. Verified by reading the workflow.
- [ ] Fix the Ranger Mini 1.0 note in `README.md:46`. It names `class RangerMiniV1Robot`, which does not exist; the API is `RangerRobot(RangerRobot::Variant::kRangerMiniV1)`. Verified by grep.

## Follow-ups

- [ ] Expose `bms_extend_state` in the Scout and Ranger Python bindings (`python/ugv_sdk_py/src/scout_robot.cpp:106`, `ranger_robot.cpp:97`), as `hunter_robot.cpp:105` does.
- [ ] Let callers detect a stalled BMS extended frame. `CommonSensorStateMsgGroup::time_stamp` tracks only the basic frame (`agilex_base.hpp`, `UpdateCommonSensorState()`).

## Pending decisions and questions

- [ ] Ask AgileX which Tracer hardware speaks protocol V1, and its full-scale linear and angular speeds. This blocks porting Tracer V1, the `TracerRobot` wrapper class and Tracer BMS from agilexrobotics/ugv_sdk 62f4539 and e87b71c. Their version scales V1 commands against `BunkerLimits` (3.0 m/s, 2.5235 rad/s).
- [ ] Ask AgileX which Bunker motor-reading problem agilexrobotics/ugv_sdk c2f2aa0, 3f35979 and f2704ea addressed. The three commits change the motor ID offset and actuator array size, then revert both.
- [ ] Decide whether `HunterV1Limits::max_angular` (`include/ugv_sdk/details/protocol_v1/robot_limits.hpp`) should be 25.5° in radians (0.44506) instead of 0.444. `docs/protocol_v1/HUNTER用户手册.pdf` table 3.3 sets byte [3] full scale to 25.5°, so commands are scaled about 0.24 % high today. Changing it changes robot motion. Verified by encoding both values in a probe that mirrors `ProtocolV1Parser::EncodeMessage`.
- [ ] Decide whether Bunker V1, V2 and Pro report BMS state. `include/ugv_sdk/details/robot_base/bunker_base.hpp:64-66` returns an empty state, and aacb74a records no reason. AgileX's tree reports BMS for all Bunker models.
