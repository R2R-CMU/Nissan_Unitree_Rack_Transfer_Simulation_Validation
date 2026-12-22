#!/bin/bash
cd "$(dirname "$0")"
R=${RAW_DIR:?set RAW_DIR}; O=${OUT_DIR:-$(pwd)/../release_matrix}
P=${PYTHON:-python3}
$P -B opening_exit_matrix.py b2_V1 V1 2 0 0 0 0 $R $O
$P -B opening_exit_matrix.py b2_V2 V2 2 0 0 0 0 $R $O
$P -B opening_exit_matrix.py b3_V2 V2 3 0 0 0 0 $R $O
$P -B opening_exit_matrix.py b5_V1 V1 5 0 0 0 0 $R $O
$P -B opening_exit_matrix.py b5_V2 V2 5 0 0 0 0 $R $O
$P -B opening_exit_matrix.py off_y_plus2 V1 3 2 0 0 0 $R $O
$P -B opening_exit_matrix.py off_y_minus2 V1 3 -2 0 0 0 $R $O
$P -B opening_exit_matrix.py off_z_plus2 V1 3 0 2 0 0 $R $O
$P -B opening_exit_matrix.py off_z_minus2 V1 3 0 -2 0 0 $R $O
$P -B opening_exit_matrix.py off_yaw_plus2 V1 3 0 0 2 0 $R $O
$P -B opening_exit_matrix.py off_yaw_minus2 V1 3 0 0 -2 0 $R $O
$P -B opening_exit_matrix.py off_pitch_plus2 V1 3 0 0 0 2 $R $O
$P -B opening_exit_matrix.py off_pitch_minus2 V1 3 0 0 0 -2 $R $O
echo ALLDONE
