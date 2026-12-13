# December trim station

The December workcell uses a separately controlled, checksum-verified geometry directory. Set TRIM_ROOT to the read-only, approved workcell and TRIM_RUNS to a new private archive. The public code does not include supplier meshes, logs containing geometry, calibration photos, documents or private recordings. Start with `python -m trimstack.job` from the repository root.

The prior station used different console and onboard code trees. Branch `release/8770-2026-12-13` has a tested reconstruction script and checksums for both. The original recording trees remain on the workstation. Historical proxy scores do not apply to this workcell.
