# Port 8770 prior station, 13 December 2026

Two processes used different source trees. Run `bash release8770/restore.sh /new/absolute/path` from this branch to reconstruct both sets and verify the complete source and runtime asset manifests. It reads shared files from this Git revision. Keep the checkout available for the robot link. The station runs the operator console with the policy tree configured as its onboard project. Use the original isolated runtimes and SONIC weights. Do not mix the two fullstack folders.

The release preserves the 4 ms proxy cart experiment. On the workstation the rollback archive also contains the original unit configuration, robot tree, SONIC weights and media. Large recording trees and historical journals remain at their original paths. Neither model caches nor private recordings belong in this public branch. Use the original service after removing the December service override to restore the station on that host.
