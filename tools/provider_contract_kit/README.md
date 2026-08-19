# Third-party Provider Contract Kit

A provider is accepted only when its manifest passes the static capability check and its ROS graph passes the runtime checks.

## Static

```bash
validate_system_profile <robot-profile.yaml> <provider-manifest.yaml> --mode mapping
```

## Runtime

Source the workspace and run:

```bash
python3 tools/provider_contract_kit/validate_provider.py \
  --namespace /slam/providers/my_provider --mode mapping --timeout 10
```

The provider must expose `provider_info`, `reset_session`, `runtime_status_v1` and the mode-specific data topic. Canonical providers must not publish `/tf` or `/tf_static`; `slam_node` remains the sole canonical TF authority.
