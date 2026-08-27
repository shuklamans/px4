# RATO Launch Gazebo Plugin

## Overview

`RATOLaunchPlugin` is a Gazebo simulation plugin for Rocket Assisted Take Off (RATO) on fixed-wing vehicles.

The plugin:
- Loads a time-vs-thrust profile from a CSV file.
- Waits for an external ignition command.
- Applies the interpolated thrust force to a specified vehicle link.
- Uses linear interpolation between thrust-profile points.
- Supports resetting the RATO system through the ignition topic.

## Files

- `CMakeLists.txt` — Builds the shared Gazebo plugin library.
- `RATOLaunchSystem.cpp` — Plugin implementation.
- `RATOLaunchSystem.hpp` — Plugin class declaration and data structures.
- `README.md` — Documentation.

## Configuration

The plugin reads the following SDF parameters:

- `robotNamespace`
- `link_name`
- `ignitionTopic`
- `thrustProfileCSV`
- `direction`

The default ignition topic is `/rato_ignition`, and the default thrust direction is `(1, 0, 0)`.

## Thrust CSV Format

The CSV should contain time in seconds and thrust in Newtons, for example:

```csv
time_s,thrust_N
0,0
0.02,7700
0.5,8150
1,7850
...
3.25,0
```

The plugin loads the points, sorts them by time, and uses linear interpolation to determine thrust at the current elapsed time.

## Launch Sequence

1. The plugin is configured for the Gazebo model.
2. It subscribes to the ignition command topic.
3. A `true` Boolean ignition command starts the RATO sequence.
4. The plugin records the ignition time.
5. During the launch, the current thrust is obtained from the CSV profile.
6. The thrust vector is applied as an external world wrench to the configured link.
7. When the burn profile ends, the launch status changes to `VEHICLE_LAUNCHED`.
8. A `false` ignition command resets the system to standby.

## Build

From the plugin directory, configure/build it as part of the PX4/Gazebo build environment using the project's CMake configuration.

The CMake file builds:

```text
RATOLaunchPlugin
```

as a shared library and links against the PX4 Gazebo messages and Gazebo sensor, plugin, simulation, and transport libraries.

## Source

Separated from the uploaded RATO launch plugin text. The source contains the PX4 Development Team copyright/license header and the implementation/configuration shown in the original file.
