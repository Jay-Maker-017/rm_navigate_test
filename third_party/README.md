# ROS dependencies included in the repository

The simulation builds the following snapshots from this directory. Submodules,
Git remotes and hardware SDKs are not needed.

| Directory | Upstream revision | Included files and integration changes |
| --- | --- | --- |
| [point_lio](point_lio) | [PolarBear `e85e795`](https://github.com/SMBU-PolarBear-Robotics-Team/point_lio/tree/e85e79558cf746f6699888a54285fe48b3b0ac71) | ROS node, interfaces and configuration. Optional diagnostics write to `log/point_lio/`; the default simulation config leaves them off. |
| [small_gicp_relocalization](small_gicp_relocalization) | [PolarBear `1df063e`](https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization/tree/1df063ee6f67b592e1da47e2a21ded00321c0906) | ROS node and configuration. CMake uses the adjacent small_gicp directory and the system Eigen package. |
| [small_gicp](small_gicp) | [Kenji Koide `ad72715`](https://github.com/koide3/small_gicp/tree/ad7271525934970ce94a65d473a13926eabc7056) | CMake, headers and source. Standalone documentation assets and datasets are omitted. |
| [livox_ros_driver2](livox_ros_driver2) | [PolarBear `524e14a`](https://github.com/SMBU-PolarBear-Robotics-Team/livox_ros_driver2/tree/524e14a1ec714e427bde729a8f869bb7acd8507d) | Two unchanged ROS message definitions and a simulation package that generates their type support. The real driver, vendor SDK and binaries are omitted. |

The PolarBear revisions are the ones referenced by the
[`pb2025_sentry_nav` snapshot](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav/tree/8b23e297279a1eebba2f7a72659f2cd9e25c8c22).
The upstream notices are retained in each source directory; Point-LIO also
includes a separate license under `include/IKFoM/`.
