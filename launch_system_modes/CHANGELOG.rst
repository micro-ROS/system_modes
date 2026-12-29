^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package launch_system_modes
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.11.1 (2026-12-29)
-------------------
* No changes.

0.11.0 (2026-12-28)
-------------------
* Reuse the standard launch loggers and share the service wait timeout between node and system actions (`#114 <https://github.com/micro-ROS/system_modes/pull/114>`_).

0.10.0 (2026-12-17)
-------------------
* Drop unused osrf_pycommon dependency, removed from Rolling; declare launch_ros and lifecycle_msgs; fix setup.py version and install_requires (`#106 <https://github.com/micro-ROS/system_modes/issues/106>`_)
* Remove unused importlib-metadata dependency (`#102 <https://github.com/micro-ROS/system_modes/issues/102>`_)
* Keep launch event handlers compatible with Humble and current Rolling (`#104 <https://github.com/micro-ROS/system_modes/issues/104>`_, `#105 <https://github.com/micro-ROS/system_modes/issues/105>`_)
* Declare pytest via extras_require, so colcon runs the tests (`#104 <https://github.com/micro-ROS/system_modes/issues/104>`_)
* Remove unused nonlocal declarations, flake8 F824 (`#104 <https://github.com/micro-ROS/system_modes/issues/104>`_)
* Arne Nordmann maintains the packages again, on a best-effort basis (`#107 <https://github.com/micro-ROS/system_modes/issues/107>`_)
* Affiliation of Arne Nordmann changed to private (`#92 <https://github.com/micro-ROS/system_modes/issues/92>`_)
* Contributors: Arne Nordmann, Michael Carlstrom, Ralph Lange

0.9.0 (2020-07-21)
------------------

* More flexibility in specifying the default mode, any mode can be now default mode
  https://github.com/micro-ROS/system_modes/issues/69

0.8.0 (2020-04-22)
------------------

* Launch integration, i.e. launch actions, events, and event handlers for system modes
