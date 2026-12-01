# Source and media credits / 源码与素材归属

- The OTIS localization mode core comes from the EIT OTIS ROS 2 project package. Its project manifest declares Apache-2.0. This snapshot preserves the original file and comments. See [LICENSE](LICENSE).
- The two C++ patches target [liangheming/FASTLIO2_ROS2 at 7baa59f](https://github.com/liangheming/FASTLIO2_ROS2/tree/7baa59f7339ba88ce3b646fe35b23f61031c5d3f). The patch context comes from the upstream `fastlio2` and `localizer` packages. Their license texts are in [LICENSES](LICENSES/). Obtain the estimator, other upstream packages and dependencies directly from their respective repositories and retain their notices.
- [HKU-MARS FAST_LIO](https://github.com/hku-mars/FAST_LIO) is the research upstream. Cite Xu et al., [FAST-LIO2: Fast Direct LiDAR-Inertial Odometry](https://doi.org/10.1109/TRO.2022.3141876), IEEE Transactions on Robotics. The HKU-MARS implementation distributes under its own GPLv2 license.
- The original shaft animation bundles Three.js. Its embedded MIT notice and copyright are preserved. The prototype photograph is supplied by the project owner. Code license terms apply to code and accompanying documentation. Demo visuals and marks retain their respective ownership.
- The two historical CSV extracts publish sample order, external Z in metres and the reported topic rate. See [historical data notes](data/README.md).
- The [OTIS cabinet ROS package and WebUI](ros2/otis_cabinet_bridge/) inherit the Apache-2.0 declaration in their project manifest. The [PX4 adapter](ros2/fastlio2_px4_bridge/) is marked MIT in its archived manifest.
- The [Livox driver timestamp patch](patches/livox_stamp.patch) targets Livox SDK's ROS driver at `b6ff7d1`. Its upstream notice is in [LICENSES](LICENSES/).
- The [flight-script snapshot](engineering/flight-script-reference/) is an OTIS project contribution distributed with the project source.
