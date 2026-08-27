# Hold-Down Release Gazebo Plugin

## Overview

`HolddownReleasePlugin` is a Gazebo simulation plugin that constrains a vehicle to a ground anchor using a detachable fixed joint. The joint is created at startup and removed when a Boolean release command is received.

## Files

- `CMakeLists.txt` — Builds the shared Gazebo plugin library.
- `HolddownReleaseSystem.cpp` — Plugin implementation.
- `HolddownReleaseSystem.hpp` — Plugin declaration and state.
- `README.md` — Documentation.

## SDF Parameters

- `robotNamespace`
- `childLink` — aircraft link to constrain.
- `parentLink` — ground anchor link.
- `releaseTopic` — Gazebo transport release topic.

Defaults in the source:

- `childLink`: `base_link`
- `parentLink`: `holddown_anchor`
- `releaseTopic`: `/rato_ignition`

## Operation

1. Resolve the aircraft child link.
2. Resolve the parent/anchor link.
3. Create a detachable `fixed` joint between them.
4. Subscribe to the release topic.
5. On a Boolean `true` release command, request removal of the joint.
6. The vehicle becomes free after the joint is removed.

If the parent link is not found in the vehicle model, the implementation searches the complete Entity Component Manager, allowing the anchor to exist in a separate static model.

## Topic

The subscription topic is constructed as:

```text
/<robotNamespace>/<modelName><releaseTopic>
```

## Build

The CMake file builds `HolddownReleasePlugin` as a shared library and links against Gazebo Plugin, Gazebo Sim, and Gazebo Transport.
