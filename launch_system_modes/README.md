General information about this repository, including legal information, build instructions and known issues/limitations, can be found in the [README](../README.md) of the repository root.

# The launch_system_modes package

This [ROS 2](https://index.ros.org/doc/ros2/) package provides launch actions, events, and event handlers for the use of the [system_modes](../system_modes/) package.

## Launch System Modes Package

The actions, events, and event handlers implemented for system modes are:

### Actions

Two launch actions are implemented for system modes:

* `System`: Declares a *system*, consisting of further system parts, allowing system mode specific launch events and event handlers.
* `Node`: Declares a *node*, i.e. a lifecycle node with system modes. It inherits from the [launch_ros/lifecycle_node](https://github.com/ros2/launch_ros/blob/master/launch_ros/launch_ros/actions/lifecycle_node.py) action and allows further system mode specific events and event handlers.

### Events

* `ChangeMode`: Trigger a mode change in a `System` or `Node`
* `ChangeState`: Trigger a state transition in a `System`, since [launch_ros/ChangeState](https://github.com/ros2/launch_ros/blob/master/launch_ros/launch_ros/events/lifecycle/change_state.py) only works for lifecycle nodes, not systems.
* `ModeChanged`: Emitted when a `System` or `Node` changed its mode.
* `StateTransition`: Emitted when a `System` changed its state, since [launch_ros/StateTransition](https://github.com/ros2/launch_ros/blob/master/launch_ros/launch_ros/events/lifecycle/state_transition.py) only works for lifecycle nodes, not systems.

### Event Handlers

* `OnModeChanged`: Event handler for mode changes of a `System` or `Node`
* `OnStateTransition`: Event handler for state transitions of a `System`

## Examples

The [drive base example](../system_modes_examples/launch/example_system_start_drive_base.launch.py)
uses lifecycle launch events to configure and activate a node, then switches it to
`FAST` with system modes events. The
[system example](../system_modes_examples/launch/example_system_started.launch.py)
configures and activates a modeled subsystem, then switches it to `PERFORMANCE`.
Follow the [example walkthrough](../system_modes_examples/README.md#running-the-example)
to run either variant.
