# RTX 5090 validation logs

This snapshot contains 3,423,138 paths from 208 team deployment trees and station diagnostics. The capture covered 2026-12-02T08:17:25.755091+00:00 through 2026-12-02T08:23:36.838530+00:00. The list of run prefixes includes individual trials, shipment runs and partial runs.

- [Compressed numerical traces, sensor stills, logs and frozen code](https://github.com/R2R-CMU/Nissan_Unitree_Rack_Transfer_Simulation_Validation/releases/tag/station-5090-20261202t081725z)
- [Browse plain per-run controller, worker, service and operator logs and scores](../logs/)
- [New or changed source paths, sizes, object hashes and corresponding release assets](paths.jsonl.gz)
- [Run prefixes](runs.txt)
- [Capture totals and release asset checksums](snapshot.json)
- [Files screened out or unavailable during capture](exclusions.json)

Every unique file is stored under `objects/<SHA-256>` in one compressed tar asset. The first snapshot is a complete manifest. Later manifests list changed paths and refer to their parent snapshot. A row's `release` field identifies the original asset even if it came from an earlier release. Rows without the field use their own snapshot's release. The publisher resolves the manifest chain with `locate PATHS_MANIFEST LOGICAL_PATH`. Download the returned shard under `ASSET_DIRECTORY/RELEASE_NAME/` and run `restore PATHS_MANIFEST LOGICAL_PATH ASSET_DIRECTORY DESTINATION`. Prior versions remain accessible in their original snapshot.

The station was live during capture. Each log is a consistent file read within the capture window. SQLite history was copied through the online backup interface. The service journal covers the user's project-specific systemd units through the start of capture. Video bitstreams, credentials, model weights, software environments and external vendor directories are excluded. Original filenames and source folders identify which measurements were collected together.
