This document is a declaration of software quality for the `system_modes` package, based on the guidelines in [REP-2004](https://www.ros.org/reps/rep-2004.html).

# System Modes Quality Declaration

The package `system_modes` claims to be in the **Quality Level 4** category.

It does not meet Quality Level 3: the version is not yet stable (< 1.0.0, requirement 1.ii), and Windows, a tier 1 platform, is not supported. See also the known issues in the [README](../README.md#known-issueslimitations).

Below are the rationales, notes, and caveats for this claim, organized by each requirement listed in the [Package Quality Categories in REP-2004](https://www.ros.org/reps/rep-2004.html).

## Version Policy [1]

### Version Scheme [1.i]

`system_modes` uses `semver`.

### Version Stability [1.ii]

`system_modes` is not yet at a stable version, i.e. `< 1.0.0`.
The current version can be found in its [package.xml](package.xml), and its change history can be found in its [CHANGELOG](CHANGELOG.rst).

### Public API Declaration [1.iii]

All symbols in the installed headers are considered part of the public API.

All installed headers are in the `include` directory of the package, headers in any other folders are not installed and considered private.

### API and ABI Stability [1.iv]/[1.v]/[1.vi]

`system_modes` contains C++ code. Before 1.0.0 there is no API or ABI stability guarantee. Changes that break API or ABI increment the minor version and are released into Rolling only, not into a released ROS distribution.

## Change Control Process [2]

### Change Requests [2.i]

All changes occur through a pull request.

### Contributor Origin [2.ii]

This package uses DCO as its confirmation of contributor origin policy. More information can be found in [CONTRIBUTING](../CONTRIBUTING.md).

### Continuous Integration [2.iv]

All pull requests must pass CI. CI builds and tests on Ubuntu for all supported ROS distributions, but not on Windows or macOS.
Latest build results can be seen [here](https://github.com/micro-ROS/system_modes/actions).

### Documentation Policy [2.v]

All pull requests must resolve related documentation changes before merging.

## Documentation [3]

### Feature Documentation [3.i]

The features of `system_modes` are documented in its [README](README.md).

### License [3.iii]

The license for `system_modes` is Apache 2.0, and a summary is in each source file, the type is declared in the [`package.xml`](./package.xml) manifest file, and a full copy of the license is in the [`LICENSE`](../LICENSE) file.

### Copyright Statements [3.iv]

The copyright holders each provide a statement of copyright in each source code file in `system_modes`. The copyright linter is currently disabled in [CMakeLists.txt](CMakeLists.txt).

## Testing [4]

### Feature Testing [4.i]

Unit tests cover model parsing, mode inference, rules parsing, the mode observer and the mode monitor. For the mode manager, unit tests cover its requests to the parts of a system and rule-triggered deactivation. Launch tests cover the mode manager with flat hierarchies of lifecycle and non-lifecycle nodes, and the state and mode reported by mode manager and mode monitor for a nested hierarchy. The known issues listed in the README are not covered by tests.
Tests are located in the [`test`](https://github.com/micro-ROS/system_modes/tree/master/system_modes/test) directory.

### Coverage [4.iii]

Line coverage is tracked, see [codecov](https://codecov.io/gh/micro-ROS/system_modes). There is no coverage target.

### Linters and Static Analysis [4.v]

`system_modes` uses the ROS 2 standard linters and static analysis tools for a C++ package (except the copyright linter, see [3.iv]) and passes them in CI.

## Dependencies [5]

Below are evaluations of each of `system_modes`'s run-time and build-time dependencies that have been determined to influence the quality.

It has several "buildtool" dependencies, which do not affect the resulting quality of the package, because they do not contribute to the public library API.

It also has several test dependencies, which do not affect the resulting quality of the package, because they are only used to build and run the test code.

### Direct and Optional Runtime ROS Dependencies [5.i]/[5.ii]

`system_modes` has the following runtime ROS dependencies:

#### `rclcpp`

The `rclcpp` package provides the ROS client library in C++. It is **Quality Level 1**, see its [Quality Declaration document](https://github.com/ros2/rclcpp/blob/rolling/rclcpp/QUALITY_DECLARATION.md).

#### `rclcpp_lifecycle`

The `rclcpp_lifecycle` package provides the ROS 2 standard lifecycle in C++. It is **Quality Level 1**, see its [Quality Declaration document](https://github.com/ros2/rclcpp/blob/rolling/rclcpp_lifecycle/QUALITY_DECLARATION.md).

#### `system_modes_msgs`

The `system_modes_msgs` package provides the message and service definitions of system modes. It is part of this repository and has no quality declaration.

### Direct Runtime non-ROS Dependency [5.iii]

`system_modes` has no run-time or build-time dependencies that need to be considered for this declaration.

## Platform Support [6]

`system_modes` builds and is tested on Ubuntu. Windows and macOS are not supported, see [#35](https://github.com/micro-ROS/system_modes/issues/35) and [#86](https://github.com/micro-ROS/system_modes/issues/86).

## Security

### Vulnerability Disclosure Policy [7.i]

This package conforms to the Vulnerability Disclosure Policy in [REP-2006](https://www.ros.org/reps/rep-2006.html).
