# Remote provider localization pose, V1 contract.
#
# V1 freezes this field shape. Semantics may evolve on V1 by bumping
# contract_minor (additive capability/semantic changes only). Any field
# shape change (added, removed, or re-typed fields) requires a V2 message.
#
# Localization poses are sequenced within a provider stream. Consumers must
# handshake against ProviderRuntimeStatusV1 before accepting poses: the
# status establishes provider identity, session id, and stream revision.

uint32 contract_minor

# Provider identity and session handshake fields.
string provider_id
string provider_instance
string session_id

# Stream revision and monotonic localization sequence inside that revision.
# localization_sequence is monotonically increasing within the stream and
# is never reused after a reset: a reset starts a fresh monotonically
# increasing sequence whose values do not overlap the previous one.
uint64 stream_revision
uint64 localization_sequence

# Measurement time of the underlying sensor data.
builtin_interfaces/Time measurement_stamp

# Canonical, non-empty frame names. vendor-specific aliases such as
# camera_init or body are forbidden here.
string map_frame
string odom_frame
string base_frame

# Map-frame pose of base_frame in map_frame at measurement_stamp: the
# scan-to-map localization result.
geometry_msgs/PoseWithCovariance map_pose

# Atomically paired odom-frame pose of base_frame in odom_frame at the same
# measurement_stamp (e.g. the FastLIO odometry estimate used as the prior
# for the scan-to-map registration).
geometry_msgs/PoseWithCovariance odom_pose

# Whether the scan-to-map registration converged for this pose.
bool converged

# Registration quality of the scan-to-map match (e.g. the ICP/FastLIO fit
# score); lower values indicate a better fit. This is a relative quality
# indicator only and is not portable across providers.
float32 quality
