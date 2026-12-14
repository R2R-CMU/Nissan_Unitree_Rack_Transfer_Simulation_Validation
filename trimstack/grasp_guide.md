# Right-hand grasp experiments

These are simulation diagnostics. No candidate has passed transport, insertion, release and return. Keep generated files, scans and derived parts in the private work directory. No physical robot is addressed by these commands.

## Reproduce from a clean checkout

Use a Python environment with NumPy, SciPy, trimesh and native MuJoCo. Run from the repository root with the checksum-verified workcell exposed as TRIM_ROOT and a fresh private path as OUT. The normal search uses up to three CPU processes. The simulation timestep comes from the frozen MJCF.

```sh
umask 077
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m trimstack.grasp_experiment "$TRIM_ROOT" "$OUT/main" --workers 3
python -m trimstack.grasp_pinch "$TRIM_ROOT" part3 "$OUT/pinch"
python -m trimstack.grasp_pinch "$TRIM_ROOT" section-3 "$OUT/pinch" \
  --package "$OUT/main/cad" --spec "$OUT/main/section-3_spec.json"
python -m trimstack.grasp_tests "$OUT/main" "$OUT/pinch"
python -m trimstack.grasp_audit "$TRIM_ROOT" "$OUT/scan_audit.json" \
  "$OUT/main/part1.json" "$OUT/main/part2.json" "$OUT/pinch/part3.json"
```

The batch creates three separate measured banks plus three synthetic shape variants. The variants have changed lengths and sections. Their mass changes at constant effective density. Each goes through the same fresh CAD ingestion, hand sampler, inverse transforms and physical screening. The two-pad inverse search is a second experiment for a class that returned no opposed grip in the broad search. Keep its results separate. It sets the desired spacing from the actual width of a near-mouth section of the mesh, then optimizes the six wrist coordinates and seven digit angles. It does not move the workpiece to make gripping easier.

The main validation file counts results by stage and contact profile. The intersection column counts the same command and condition passing both profiles. A failed or empty family must stay in the report. These are search and sensitivity counts, never independent plant attempts. Each private part JSON records metadata and motor commands. Its companion trials JSON includes tested commands, rejections, budget exclusions, forces, slip, support and failure reasons. Compare their artifact keys before combining reports. Record the repository commit and environment alongside the experiment directory.

## Add a new shape

Start with a watertight, outward-facing, single solid in metres. Align its axes to the supported family and center the bounding box at the origin. Keep any origin transform with the CAD. The part needs a measured mass or an explicitly bounded estimate. Use the synthetic cases only as examples for the JSON schema. Replace all values with appropriate measurements and approved operating limits.

```sh
python -m trimstack.grasps "$TRIM_ROOT" new_shape "$OUT/new" \
  --mesh "$MESH_IN_METRES" --spec "$MEASURED_SPEC" --hand-mjcf "$TRIM_ROOT/trial.xml"
```

The material and geometry specification requires units set to m, material, friction, mass_kg, mass_bounds_kg, payload_limit_kg and source_slot. Set wrist_limit_Nm for the engineering budget. Specify quat_wxyz for support, destination_quat_wxyz as a list of allowed single-part orientations and destinations as a compatible list of openings if these differ from the assigned class. Unknown symmetries default to none. Restrict contacts with approved_contact_boxes_m and keep_out_boxes_m. Each is a list of pairs of XYZ lower and upper corners in the part frame. Omitting masks leaves all sampled surface patches eligible for diagnostics. The supplied default hand description expects the same Dex3-1 frames, seven motor names and pad conventions. A different hand needs new force limits, joint mappings and sampling kinematics.

New CAD uses local convex patches at two resolutions. Released parts always use their original standard and fine hull sets. Inertia comes from one solid, never the sum of overlapping hulls. Check fine features and raw scan coverage separately. The scan audit measures each intended skin point against original open scan triangles. A missing reverse wall, thin back feature or possible clip remains unverified even when a pose can hold in simulation. Contacts over 2 mm from measured data need inspection. A near match does not establish material strength. The audit never exposes scans to runtime.

## Interpret the diagnostics

1. Geometry screening samples near-mouth surfaces and checks the same right hand in an offline design fixture. It samples approach, closure, digit gaps and rack clearance. A contact estimate more than 3 mm from the exact repaired skin is rejected. Initial finger contact is a planned point, not a measurement from physical hardware.
2. Full-draw screening drives the wrist with a force-limited fixture. Grip motors use the released actuator limits, proportional gain 10 and derivative gain 0.12. The part is free in gravity. A candidate must clear the opening and keep opposing digits on the part with no shelf support at the final hold. Limits include 15 mm peak position change relative to wrist translation and 0.15 rad angular change. The slow short stroke intentionally permits continued shelf support. It tests only whether an initial pull is feasible.
3. The perturbations change offsets, roll, control delay, friction, contact time constant, mass and center of mass. If no full-draw command passes both profiles, two geometric candidates are tested as failure probes. This is a bounded sensitivity check. Distinct closures on a shared contact cluster do not constitute independent evidence.
4. Runtime calls rank on estimated poses. It composes T_world_part with T_part_hand and can exclude previously tried clusters, require a minimum clearance and invoke an estimated-world feasibility callback. The default list is for supervised simulation diagnostics. Use validated_only=True for any transfer qualification. The current transfer-qualified set is empty.
5. Repeat reach and load checks on the mobile G1. The fixture has no neighboring stock or walking dynamics. Planning and sensing must handle real occupied neighbors, part orientation, ambiguous views and remaining clearance. Bench results cannot certify a robot trajectory, carry, insertion, extraction by a worker or a Nissan KPI.
