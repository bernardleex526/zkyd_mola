# Remote provider local-map frame, V1 contract.
#
# V1 freezes this field shape. Semantics may evolve on V1 by bumping
# contract_minor (additive capability/semantic changes only). Any field
# shape change (added, removed, or re-typed fields) requires a V2 message.
#
# Frames are sequenced within a provider stream. Consumers must handshake
# against ProviderRuntimeStatusV1 before accepting frames: the status
# establishes provider identity, session id, and stream revision.

uint32 contract_minor

# Provider identity and session handshake fields.
string provider_id
string provider_instance
string session_id

# Stream revision and monotonic frame sequence inside that revision.
uint64 stream_revision
uint64 frame_sequence

# Measurement time of the underlying sensor data.
builtin_interfaces/Time measurement_stamp

# Canonical, non-empty frame names. vendor-specific aliases such as
# camera_init or body are forbidden here.
string odom_frame
string base_frame

# Odometry pose of base_frame in odom_frame at measurement_stamp.
geometry_msgs/PoseWithCovariance odom_pose

# Local point cloud in its own frame (local_cloud.header.frame_id).
sensor_msgs/PointCloud2 local_cloud

# Quality of the odometry estimate in [0, 1].
float32 quality
