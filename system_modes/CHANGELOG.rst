^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package system_modes
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.11.1 (2026-12-29)
-------------------
* Fix the reported state and mode not converging to the requested ones, if the mode manager or monitor receives requests or events in an unexpected order (`#119 <https://github.com/micro-ROS/system_modes/pull/119>`_).
* Fix sub-systems ending up in their default mode instead of the requested one; on a mode change, the mode manager no longer requests a separate activation of sub-systems (`#120 <https://github.com/micro-ROS/system_modes/pull/120>`_).
* Add a launch test for the order of requests and events, and unit tests for targets and for the requests to sub-systems (`#119 <https://github.com/micro-ROS/system_modes/pull/119>`_, `#120 <https://github.com/micro-ROS/system_modes/pull/120>`_).
* Update the feature testing section of the quality declaration.

0.11.0 (2026-12-28)
-------------------
* Fix inference for nested systems and add regression coverage (`#114 <https://github.com/micro-ROS/system_modes/pull/114>`_).
* Validate mode and part references at startup and report configuration errors (`#117 <https://github.com/micro-ROS/system_modes/pull/117>`_).
* Correct transition request start states, track successive mode changes, and fix rule-triggered deactivation (`#114 <https://github.com/micro-ROS/system_modes/pull/114>`_).
* Document known issues and update the quality declaration to Level 4 (`#113 <https://github.com/micro-ROS/system_modes/pull/113>`_).
* Shut down rclcpp during test teardown (`#116 <https://github.com/micro-ROS/system_modes/pull/116>`_).

0.10.0 (2026-12-17)
-------------------
* Replace ament_target_dependencies, removed in Lyrical, with target_link_libraries (`#103 <https://github.com/micro-ROS/system_modes/issues/103>`_)
* Export CMake targets: downstream packages link ``system_modes::mode`` instead of using ``system_modes_INCLUDE_DIRS``/``system_modes_LIBRARIES`` (`#104 <https://github.com/micro-ROS/system_modes/issues/104>`_)
* Fix tests for current Rolling, give launch tests more time, fix cpplint include order (`#104 <https://github.com/micro-ROS/system_modes/issues/104>`_)
* Windows support (`#100 <https://github.com/micro-ROS/system_modes/issues/100>`_)
* Quality declaration according to REP 2004 (`#64 <https://github.com/micro-ROS/system_modes/issues/64>`_)
* Arne Nordmann maintains the packages again, on a best-effort basis (`#107 <https://github.com/micro-ROS/system_modes/issues/107>`_)
* Affiliation of Arne Nordmann changed to private (`#92 <https://github.com/micro-ROS/system_modes/issues/92>`_)
* Contributors: Arne Nordmann, Dhruv Patel, Ralph Lange, Silvio Traversaro

0.9.0 (2020-07-21)
------------------

* More flexibility in specifying the default mode, any mode can be now default mode
  https://github.com/micro-ROS/system_modes/issues/69

0.8.0 (2020-04-22)
------------------

* Launch integration, i.e. launch actions, events, and event handlers for system modes

0.7.1 (2020-04-22)
------------------

* Improved metadata for ROS 2 package releases

0.7.0 (2020-04-22)
------------------

* Launch tests now using launch_ros node action https://github.com/micro-ROS/system_modes/pull/72
* Introduced separate interface package, system_modes_msgs https://github.com/micro-ROS/system_modes/pull/74

0.6.0 (2020-03-16)
------------------

* Introduced mode observer https://github.com/micro-ROS/system_modes/issues/59
* Mode manager prevents redundant mode changes https://github.com/micro-ROS/system_modes/pull/67
* Minor bugfix in inference

0.5.0 (2020-03-16)
------------------
* Atomic parameter setting https://github.com/micro-ROS/system_modes/issues/59
* Bug fixing
* More tests

0.4.2 (2020-12-17)
------------------
* Error handling and rules feature no longer experimental
* Fixed bugs in monitor and tests

0.4.1 (2020-10-29)
------------------
* Include experimental error handling and rules feature
* https://github.com/micro-ROS/system_modes/issues/13
* CI for ubuntu 20.04 ROS 2 rolling

0.4.0 (2020-09-30)
------------------
* publish inferred state and mode transitions
* https://github.com/micro-ROS/system_modes/issues/42

0.3.0 (2020-07-23)
------------------
* removed boost dependencies (was: program options)
* changed mode service specifications (less redundancy)
* https://github.com/micro-ROS/system_modes/issues/24

0.2.3 (2020-07-23)
------------------
* improved StateAndMode struct
* testing

0.2.2 (2020-07-13)
------------------
* introduced StateAndMode struct to bundle lifecycle state and system mode

0.2.0 (2020-02-13)
------------------
* integration with ROS 2 launch
* updated docs

0.1.6 (2019-10-31)
------------------
* fixed QoS configuration for parameter event subscribers

0.1.5 (2019-10-21
-------------------
* migration to ROS 2 eloquent elusor

0.1.2 (2019-03-18)
------------------
* fixed dependencies in package.xml

0.1.1 (2019-03-08)
------------------
* first public release for ROS 2 system modes
