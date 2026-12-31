| :information_source: Maintained on a best-effort basis: releases, build fixes, and PR reviews. No active feature development. |
|-----------------------------------------------------------------------------------------------------------------------------------|

# ROS 2 System Modes

[![License](https://img.shields.io/badge/License-Apache%202-blue.svg)](https://github.com/micro-ROS/system_modes/blob/master/LICENSE)
[![Build status](https://build.ros2.org/job/Hdev__system_modes__ubuntu_jammy_amd64/badge/icon?subject=Build%20farm%3A%20Humble)](https://build.ros2.org/job/Hdev__system_modes__ubuntu_jammy_amd64/)
[![Build status](https://build.ros2.org/job/Jdev__system_modes__ubuntu_noble_amd64/badge/icon?subject=Build%20farm%3A%20Jazzy)](https://build.ros2.org/job/Jdev__system_modes__ubuntu_noble_amd64/)
[![Build status](https://build.ros2.org/job/Ldev__system_modes__ubuntu_resolute_amd64/badge/icon?subject=Build%20farm%3A%20Lyrical)](https://build.ros2.org/job/Ldev__system_modes__ubuntu_resolute_amd64/)
[![Build status](https://build.ros2.org/job/Rdev__system_modes__ubuntu_resolute_amd64/badge/icon?subject=Build%20farm%3A%20Rolling)](https://build.ros2.org/job/Rdev__system_modes__ubuntu_resolute_amd64/)
[![Build status](https://github.com/micro-ROS/system_modes/actions/workflows/ci.yaml/badge.svg)](https://github.com/micro-ROS/system_modes/actions/workflows/ci.yaml)
[![Code coverage](https://codecov.io/gh/micro-ROS/system_modes/branch/master/graph/badge.svg)](https://codecov.io/gh/micro-ROS/system_modes)

This repository explores a system modes concept that is implemented for ROS 2 in these packages:
* [system_modes_msgs](./system_modes_msgs/) provides the message types and services for system modes
* [system_modes](./system_modes/) provides a library for system mode inference, a mode manager, and a mode monitor
* [system_modes_examples](./system_modes_examples/) implements a simple example
* [launch_system_modes](./launch_system_modes/) launch actions, events, and event handlers for system modes
* [test_launch_system_modes](./test_launch_system_modes/) launch tests for the `launch_system_modes` package

## Typical data flow

```mermaid
graph LR
    F[model file<br/>systems, nodes, modes] --> M
    F --> O
    U[application,<br/>launch_system_modes] -->|change_state<br/>change_mode| M[mode_manager]
    M -->|change_state<br/>set parameters| N[lifecycle nodes]
    N --> E(["transition_event<br/>/parameter_events"])
    E -->|infer actual<br/>state and mode| M
    E --> O[mode_monitor]
    M --> Q(["transition_request_info<br/>mode_request_info"])
    Q -->|target state<br/>and mode| O

    classDef default fill:#fec,stroke:#000,color:#000;
    style M fill:#fdd
    style O fill:#fdd
    style E fill:#9f9
    style Q fill:#9ee
    style F fill:#ddd
    style U fill:#ddd
```

The model file describes the systems, their nodes, and the modes of both.
The mode manager applies requested states and modes to the nodes. Its `change_state` and
`change_mode` services respond after the downstream lifecycle and parameter services confirm
the change. A rejected or unanswered call returns `success: false`. In a multi-node request,
nodes that already applied the change keep their new configuration.

On startup the manager reads lifecycle states and the parameters defined in the model. It uses
these observations to infer the current state and mode of nodes and systems. Manager-published
`transition_event` and `mode_event` topics retain their latest event for subscribers that
request transient-local durability.
The mode manager and the mode monitor infer the actual state and mode of each system from the events of its nodes.

## Purpose of the Project

This software is not ready for production use. It has neither been developed nor
tested for a specific use case. However, the license conditions of the
applicable Open Source licenses allow you to adapt the software to your needs.
Before using it in a safety relevant setting, make sure that the software
fulfills your requirements and adjust it according to any applicable safety
standards, e.g., ISO 26262.

## How to Build, Test, Install, and Use

On Ubuntu, the CI workflow builds and tests Humble, Jazzy, Lyrical, and Rolling.
The [native CI workflow](.github/workflows/native.yaml) builds and tests
Rolling on Windows x64 and macOS arm64 with a RoboStack underlay.
These instructions describe the current `master` branch. For a released version, use
the documentation from the matching Git tag.

Put the repository or a symlink to it under your ROS 2 workspace's `src/` directory.
From the workspace root, with your ROS 2 underlay sourced, run:

```sh
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to system_modes_examples test_launch_system_modes
. install/local_setup.bash
ros2 launch system_modes_examples example_system.launch.py
```

See the [example walkthrough](./system_modes_examples/) for service calls and the monitor,
and [How to Apply](./system_modes/README.md#how-to-apply) for the model format.

## License

ROS 2 System Modes are open-sourced under the Apache-2.0 license. See the
[LICENSE](LICENSE) file for details.

For a list of other open-source components included in ROS 2 system_modes,
see the file [3rd-party-licenses.txt](3rd-party-licenses.txt).

## Quality assurance

Run the tests and linters from the workspace root after sourcing the overlay.

```sh
colcon test --packages-select launch_system_modes system_modes system_modes_examples system_modes_msgs test_launch_system_modes
colcon test-result --verbose
```

Unit tests based on [gtest](https://github.com/google/googletest) are located in the [./system_modes/test](system_modes/test) folder.

## Known Issues/Limitations

* The `ros2 lifecycle` CLI looks up a node in the ROS graph. A system or subsystem is modeled by the mode manager and has its own services. Use [the service calls in the example](./system_modes_examples/README.md#change-system-state-and-mode) to control it. See [#1](https://github.com/micro-ROS/system_modes/issues/1).
* [Error handling and rules](./system_modes/README.md#error-handling-and-rules) are experimental. A model without rules uses no automatic recovery rules.
* State inference depends on lifecycle events. Models containing non-lifecycle nodes have limited inference and rule support. See [#90](https://github.com/micro-ROS/system_modes/issues/90).
* Rules may fire against a transition that is still in progress and revert it, see [#94](https://github.com/micro-ROS/system_modes/issues/94).
* The mode monitor may miss a node's lifecycle event during startup. The node's state can remain unknown until the next lifecycle event.
* Two modes of a node with identical parameter values cannot be told apart by the mode inference, unless one of them is the requested mode.

## Acknowledgments

This activity has received funding from the European Research Council (ERC) under the European Union's Horizon 2020 research and innovation programme (grant agreement n° 780785).
