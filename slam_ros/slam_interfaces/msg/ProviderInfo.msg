# Versioned provider description for the zkyd_mola SLAM public contract.
# Returned by /slam/provider_info for lifecycle-aware consumers.
#
# Contract V1 freezes this field shape. Semantics may evolve on V1: new
# capability names and mode/health constants can be added without bumping the
# version. Any field shape change (added, removed, or re-typed fields)
# requires a new V2 interface.

uint8 MODE_MAPPING=0
uint8 MODE_LOCALIZATION=1
uint8 MODE_VALIDATION=2

uint8 HEALTH_HEALTHY=0
uint8 HEALTH_DEGRADED=1
uint8 HEALTH_ERROR=2

# Normalized capability names. Providers declare capabilities as exactly
# these strings; capabilities must never be encoded as a bitmask so that new
# capabilities can be added without changing the meaning of existing values.
string CAP_POSE="pose"
string CAP_ODOMETRY="odometry"
string CAP_MAP_OUTPUT="map_output"
string CAP_SAVE_MAP="save_map"
string CAP_LOAD_MAP="load_map"
string CAP_SESSION_RESET="session_reset"
string CAP_HEALTH="health"
string CAP_LOCALIZATION_POSE="localization_pose"

# Validation profile capability: the runtime exercises pose output and
# health reporting as a smoke check, NOT a full bag-validation gate.
string CAP_VALIDATION_PROFILE_POSE_HEALTH_SMOKE="validation_profile:pose_health_smoke"

# Version of the public contract the provider implements.
uint32 contract_major
uint32 contract_minor

# Provider identity and version.
string provider_id
uint32 provider_major
uint32 provider_minor

# Current runtime state of the provider.
uint8 mode
uint8 lifecycle_state
uint8 health
string health_message

# Capabilities declared by the provider (normalized, sorted strings).
string[] capabilities
