# 0001. Keep interface headers under `details/interface/`

- **Status:** Deferred
- **Date:** 2026-12-01
- **Decided by:** Ruixiang Du

## Decision

The interface headers stay in `include/ugv_sdk/details/interface/` for now. No reason beyond "not now" was recorded.

## Context

`include/ugv_sdk/details/interface/` holds the types callers use most: `robot_common_interface.hpp`, the six robot interfaces, `agilex_message.h` and `agilex_types.h`. The `details/` name suggests internal code, so users may not look there. The proposal was to move the folder to `include/ugv_sdk/interface/`.

Facts at the time of the decision:

- Code outside the SDK includes the old path directly. In the Weston Robot workspace this was `wr_robot_monitor` (ranger_tui), `wra_sim`, `wr_mujoco_sim` and `wra_gazebo_ros` (rm3_gazebo_sim). External users and AgileX's packages were not counted.
- `robot_common_interface.hpp` includes `details/parser_base.hpp` only for `ProtocolVersion`. A clean public folder needs that enum in its own public header.
- agilexrobotics/ugv_sdk keeps the old path.

## Options considered

- **A. Move, with one-line forwarding headers at the old paths.** Existing includes keep compiling; a later major release drops the forwarders. The review recommended this option, together with the `ProtocolVersion` split.
- **B. Move without forwarders.** Every direct includer breaks on the next release.
- **C. Keep the files and add `ugv_sdk/interface/` headers that forward into `details/`.** Nothing breaks and the tree stays closest to AgileX's, but definitions remain under `details/`.
- **D. No change for now.** Chosen.
