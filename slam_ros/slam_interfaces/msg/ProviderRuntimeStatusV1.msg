# Remote provider runtime status, V1 contract.
#
# V1 freezes this field shape. Semantics may evolve on V1 by bumping
# contract_minor. Any field shape change requires a V2 message.
#
# This is the heartbeat and the stream handshake: it establishes the
# provider identity, session id, and stream revision. Consumers reject
# frames that do not match the handshaked session/revision.

uint8 MODE_MAPPING=0
uint8 MODE_LOCALIZATION=1
uint8 MODE_VALIDATION=2

# Values match slam_interfaces/ProviderInfo health semantics.
uint8 HEALTH_HEALTHY=0
uint8 HEALTH_DEGRADED=1
uint8 HEALTH_ERROR=2

std_msgs/Header header

uint32 contract_minor

# Provider identity and session handshake fields.
string provider_id
string provider_instance
string session_id

# Current stream revision this provider is producing.
uint64 stream_revision

# Operating mode; values match ProviderInfo MODE_* constants.
uint8 mode

# lifecycle_msgs/msg/State primary state id (1 unconfigured, 2 inactive,
# 3 active, 4 finalized).
uint8 lifecycle_state

# Provider health; values match HEALTH_* constants above.
uint8 health
string health_message

builtin_interfaces/Time last_pose_stamp
builtin_interfaces/Time last_frame_stamp

uint64 accepted_frames
uint64 rejected_frames
uint64 gap_events
uint64 duplicate_events
