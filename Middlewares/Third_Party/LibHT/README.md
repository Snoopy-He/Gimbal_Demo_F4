# LibHT dependency

This project vendors only `utility/serialization`, which defines the
`LibHT::serialization` target required by the XRobot hardware modules.
It is loaded before LibXR in the project's top-level CMakeLists.txt.

Source: the matching local LibHT copy at
`E:/STM32CubeMX_Projects/my_sentry/my_sentry/lib/libht/utility/serialization`.
The source directory is recorded for provenance only; builds use this vendored
copy and do not depend on that path. Upstream dependency versions and licenses
are preserved under `utility/serialization/third_party`.
