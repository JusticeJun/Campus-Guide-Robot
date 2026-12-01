# RTAB-Map localization overlay

The native change keeps loaded localization references in the search graph at
their saved absolute map priors. It is enabled only by
`RGBD/LocalizationKeepMapPoses=true` in fixed-map localization. Loading a map
reference does not create a visual match, update `map -> odom`, refresh a
measurement timestamp, or weaken registration acceptance checks.
The seeded launch explicitly sets `Optimizer/PriorsIgnored=false` and
`RGBD/OptimizeFromGraphEnd=false` so those absolute poses stay in the map frame.

At initialization, the overlay reads saved pose-prior link metadata into a
small numeric index; it does not load every image or visual word. Each query
can request missing references among the four best nearby views, ranked by
position and heading and bounded by the existing `RGBD/MaxLocalRetrieved`
budget. Loaded views then use the original visual registration and validation
pipeline. This lets references around the moving rover enter working memory
without waiting for an accepted match in a disconnected graph component.
Ordinary topology retrieval continues when those nearby views are already
loaded. The index is discarded when the localization instance closes or
reinitializes.

Before the first accepted localization, the fixed-map core uses the predicted
relative pose for visual proximity matching. A failed projection retries the
same reference with ordinary visual matching. An accepted localization restores
the configured proximity matching policy for subsequent frames.

`fixed-map-poses.patch` applies to the official RTAB-Map
[`0.23.13-humble`](https://github.com/introlab/rtabmap/tree/25d2135b266761cfd2c0c1e772775a470802e4b0)
release, commit `25d2135b266761cfd2c0c1e772775a470802e4b0`. All original public
core and utilite headers match the installed ROS package. The patch adds a
parameter registration and leaves `Rtabmap` and `Memory` instance layouts
unchanged. Upstream's
BSD license and copyright notices remain in the original source.

Run `bash build.sh` from this directory to build the core and utilite libraries
into `~/ros2_ws/install/rtabmap_native`. The script uses a private copy of Ubuntu
OpenCV 4.5.4 development files because the ROS library links OpenCV 4.5 while the
Jetson system development headers are OpenCV 4.8. It does not install system
packages, overwrite `/opt/ros`, modify map databases, or start ROS nodes.
The build refuses a different source commit, unexpected source changes,
different installed public headers, or different generated dependency features.

The source, dependency downloads, and build products stay outside `src` in
`.cache/rtabmap_source`, `build/rtabmap_native`, and `install/rtabmap_native`.
`ROVER_RTABMAP_WORKSPACE`, `ROVER_RTABMAP_CACHE`, `ROVER_RTABMAP_BUILD`, and
`ROVER_RTABMAP_PREFIX` can override those paths. The script also finds its
workspace when invoked from the installed package. Builds use one compiler
process to bound memory use.
`nativefix.json` records the exact commit, patch, library and installed public
header hashes, so an upstream package upgrade requires revalidating the overlay.
The launch configuration must select the overlay for its RTAB-Map process;
building alone does not change any running process.
