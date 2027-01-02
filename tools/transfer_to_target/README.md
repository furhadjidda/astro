# Legacy source-transfer tools

These SCP utilities are retained for reference and are not the supported
deployment path. They use password authentication and automatically trust
unknown SSH host keys, so do not use them for a robot deployment.

For new deployments, use the [ROS 2 deployment guide](../../ros2/README.md#deploy-to-the-pi),
which builds the ARM64 container on the development host and transfers it over
SSH.

## Files

| File | Description |
|---|---|
| `transfer_to_target_ui.py` | PyQt5 interface for selecting and uploading a directory |
| `transfer_to_target.py` | Legacy command-line uploader for a fixed source set |
| `scp_transfer_settings.json` | Saved GUI settings |

The GUI requires `paramiko`, `scp`, and `PyQt5`:

```bash
python3 -m pip install paramiko scp PyQt5
```

The command-line uploader expects a `ros2/utils` directory that is not present
in this repository. Do not use it for new deployments.
