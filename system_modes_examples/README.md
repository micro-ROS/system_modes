General information about this repository, including legal information, build instructions and known issues/limitations, can be found in the [README](../README.md) of the repository root.

# The system_modes_examples package

This [ROS 2](https://index.ros.org/doc/ros2/) package provides a simple example for the use of the [system_modes](../system_modes/) package. It contains two ROS 2 LifecycleNodes, a *drive\_base* node and a *manipulator* node, and a YAML model file.

## Example Model File

The SMH file [example_modes.yaml](./example_modes.yaml) specifies an *actuation* system consisting of the *drive\_base* node and the *manipulator* node, system modes for the *actuation* system, as well as system modes for the two nodes:

* The *manipulator* node has a default mode, a *STRONG* mode, and a *WEAK* mode, configuring different values for its *max_torque*.
* The *drive\_base* node has a default mode, a *FAST* mode, and a *SLOW* mode, configuring different values for its *max_speed* and its controller (*PID* or *MPC*).
* The *actuation* system comprises of these two nodes. It has a default mode, a *PERFORMANCE* mode, and a *MODERATE* mode, changing the modes of its two nodes accordingly.

The installed [example_modes_with_namespace.yaml](./example_modes_with_namespace.yaml)
models two manipulators under the `left` and `right` namespaces. Use matching namespaces
when starting the nodes, then pass that model file to the manager.

## Running the example

Start the two lifecycle nodes and their mode manager together.

```sh
ros2 launch system_modes_examples example_system.launch.py
```

The example package also provides
[example_system_start_drive_base.launch.py](./launch/example_system_start_drive_base.launch.py),
which starts the drive base in `FAST`, and
[example_system_started.launch.py](./launch/example_system_started.launch.py),
which starts the system in `PERFORMANCE`. The unconfigured launch above is the
starting point for the walkthrough.

To display the target and observed state and mode of each part, start the monitor
in another terminal.

```sh
model="$(ros2 pkg prefix --share system_modes_examples)/example_modes.yaml"
ros2 launch system_modes mode_monitor.launch.py modelfile:="$model"
```

### Change system state and mode

Run these commands in a separate terminal. The modeled subsystem `actuation`
is served by the mode manager. The lifecycle CLI can find the real lifecycle
nodes. Use `ros2 service call` for the subsystem.

1. Start by initializing your system to inactive. The ROS 2 command:  
  $ `ros2 service call /actuation/change_state lifecycle_msgs/ChangeState "{transition: {id: 1, label: configure}}"`
  will call the according service on the mode manager, which will change the state of the two nodes to *inactive* accordingly. Observe the console output of the mode manager and the two nodes as well as the mode monitor. The mode monitor should display the following system state:
  ![mode_monitor](./doc/screenshot-monitor-inactive.png "Screenshot of the mode monitor")
1. Activate your system with the following ROS 2 command:  
  $ `ros2 service call /actuation/change_state lifecycle_msgs/ChangeState "{transition: {id: 3, label: activate}}"`
  To change the *actuation* system into active and its default mode (since no explicit mode was requested), the mode manager will set the *drive\_base* to active and leave the *manipulator* inactive, as specified in the model file.
  The mode monitor should display the following system state:  
  ![mode_monitor](./doc/screenshot-monitor-active.png "Screenshot of the mode monitor")
1. Set your system into *PERFORMANCE* mode with the following ROS 2 command:  
  $ `ros2 service call /actuation/change_mode system_modes_msgs/ChangeMode "{mode_name: 'PERFORMANCE'}"`  
  To change the *actuation* system into its *PERFORMANCE* mode, the mode manager will change the *drive\_base* to *FAST* mode and activate the *manipulator* node in its *STRONG* mode.
  The mode monitor should display the following system state:  
  ![mode_monitor](./doc/screenshot-monitor-performance.png "Screenshot of the mode monitor")
  Note, that the system state and mode as well as the node modes are indicated to be *inferred*, as explained in the [mode inference](../system_modes/README.md#mode-inference) section of the [system_modes](../system_modes/) package.
2. You can further play around with the mode inference. For example, change the mode of the two nodes explicitly so that the target mode and actual mode of the *actuation* system diverge. Execute the following two ROS 2 commands:  
  $ `ros2 service call /drive_base/change_mode system_modes_msgs/ChangeMode "{mode_name: 'SLOW'}"`  
  and  
  $ `ros2 service call /manipulator/change_mode system_modes_msgs/ChangeMode "{mode_name: 'WEAK'}"`  
  The mode monitor should display the following system state:  
  ![mode_monitor](./doc/screenshot-monitor-moderate.png "Screenshot of the mode monitor")
  Note, that the mode monitor is able to infer that the system's *actual* mode is now *MODERATE*. This is based on the fact that both its nodes are active, the *drive\_base* is in its *SLOW* mode, and the manipulator is in its *WEAK* mode. However, the last requested mode for the *actuation* system is *PERFORMANCE*, so the monitor infers that the system is still transitioning into its target mode, indicating that the actual system state is *activating* (see [lifecycle](../system_modes/README.md#lifecycle)).

### Troubleshoot a slow service call

Shell timings for `ros2 service call` include CLI startup and service discovery.
The message `waiting for service to become available...` is emitted during discovery.
To measure request time, reuse one client, wait for the service once, and time the
request and response after discovery. A system change may wait for each affected
node's lifecycle or parameter service. See [#98](https://github.com/micro-ROS/system_modes/issues/98).

### System Recovery

In order to see the [Error Handling and Rules](../system_modes/README.md#error-handling-and-rules) in action, try the following:

1. Bring the system back into its *PERFORMANCE* mode with the following command:  
  $ `ros2 service call /actuation/change_mode system_modes_msgs/ChangeMode "{mode_name: 'PERFORMANCE'}"`  
2. Deactivate the manipulator node with the following command:  
  $ `ros2 service call /manipulator/change_state lifecycle_msgs/ChangeState "{transition: {id: 4, label: deactivate}}"`  
  The system will detect a deviation between the *intended* and the *actual* system state for which it recognizes a rule, i.e. the *degrade_from_PERFORMANCE* rule from the SMH file [example_modes.yaml](./example_modes.yaml). Following this rule, the mode manager sends the *actuation* system into its default mode. This is visible in the logging output of the terminal running the mode manager:  
  ![mode_manager](./doc/screenshot-manager-deviation.png "Screenshot of the mode manager")
1. To try another rule, bring the system back into its *PERFORMANCE* mode with the following command:  
  $ `ros2 service call /actuation/change_mode system_modes_msgs/ChangeMode "{mode_name: 'PERFORMANCE'}"`  
2. This time, deactivate the drive_base node with the following command:  
  $ `ros2 service call /drive_base/change_state lifecycle_msgs/ChangeState "{transition: {id: 4, label: deactivate}}"`  
  The system will again detect a deviation between the *intended* and the *actual* system state for which it recognizes the *inactive_from_PERFORMANCE* rule. The mode manager will therefore deactivate the *actuation* system.
