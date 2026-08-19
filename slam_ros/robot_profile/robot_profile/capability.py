from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
from typing import Any
import yaml
from .profile import RobotProfile, load_profile


MODE_CAPABILITIES = {
    "mapping": {"pose", "odometry", "health", "session_reset", "map_output", "save_map"},
    "localization": {"pose", "odometry", "health", "session_reset", "localization_pose"},
    "validation": {"pose", "health"},
    "relocalization": {"pose", "odometry", "health", "session_reset", "localization_pose", "relocalization"},
}


class CapabilityError(ValueError):
    pass


@dataclass(frozen=True)
class ProviderManifest:
    provider_id: str
    mode: str
    namespace: str
    capabilities: frozenset[str]
    required_robot_capabilities: frozenset[str]
    raw: dict[str, Any]


def load_provider_manifest(path: str | Path) -> ProviderManifest:
    source=Path(path).expanduser().resolve()
    data=yaml.safe_load(source.read_text(encoding="utf-8"))
    provider=data.get("provider") if isinstance(data,dict) else None
    if not isinstance(provider,dict): raise CapabilityError("provider manifest must contain provider mapping")
    provider_id=str(provider.get("id","")).strip(); mode=str(provider.get("mode","")).strip()
    namespace=str(provider.get("namespace","")).strip().strip("/")
    caps=frozenset(str(v).strip() for v in provider.get("capabilities",[]) if str(v).strip())
    required=frozenset(str(v).strip() for v in provider.get("required_robot_capabilities",[]) if str(v).strip())
    if not provider_id or not namespace or mode not in MODE_CAPABILITIES:
        raise CapabilityError("provider id, namespace, and supported mode are required")
    missing_contract=MODE_CAPABILITIES[mode]-caps
    if missing_contract: raise CapabilityError(f"provider lacks {mode} capabilities: {sorted(missing_contract)}")
    return ProviderManifest(provider_id,mode,namespace,caps,required,provider)


def validate_compatibility(profile: RobotProfile, manifest: ProviderManifest, requested_mode: str | None=None) -> None:
    if requested_mode and manifest.mode != requested_mode:
        raise CapabilityError(f"provider mode {manifest.mode} cannot satisfy requested mode {requested_mode}")
    missing=manifest.required_robot_capabilities-profile.capabilities()
    if missing: raise CapabilityError(f"robot profile lacks provider requirements: {sorted(missing)}")


def validate_files(profile_path: str|Path, manifest_path: str|Path, requested_mode: str|None=None):
    profile=load_profile(profile_path); manifest=load_provider_manifest(manifest_path)
    validate_compatibility(profile,manifest,requested_mode)
    return profile,manifest
