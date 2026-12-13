#!/bin/bash
# Reconstruct the two separate source trees in a fresh directory.
set -eu
cd "$(dirname "$0")/.."
dest=$(realpath -m "${1:?specify a new destination}")
mkdir "$dest"
for tree in station policy; do
  mkdir "$dest/$tree"
  while read -r hash path;do
    if [ -f "release8770/$tree/$path" ]; then pathsrc="release8770/$tree/$path"; else pathsrc="$path";fi
    mkdir -p "$dest/$tree/$(dirname "$path")"
    cp -p "$pathsrc" "$dest/$tree/$path"
  done < "release8770/${tree}_all.sha256"
  list="$PWD/release8770/${tree}_all.sha256"
  (cd "$dest/$tree"; sha256sum --check --quiet "$list")
  ln -s "$PWD/robot" "$dest/$tree/robot"
done
