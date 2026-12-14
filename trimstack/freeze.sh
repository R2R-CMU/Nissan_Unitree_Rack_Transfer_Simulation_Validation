#!/usr/bin/env bash
# Build an isolated, reproducible serving tree. Does not start or replace any service.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
revision=$(git rev-parse --verify "${1:-HEAD}^{commit}")
dest="${TRIM_BUILDS:-$HOME/nissan-dec-builds}/$revision"
if [[ -e "$dest" ]]; then
    (cd "$dest" && sha256sum --quiet -c files.sha256)
    printf '%s\n' "$dest"
    exit 0
fi
mkdir -p "$(dirname "$dest")"
temp=$(mktemp -d "$dest.tmp.XXXXXX")
git archive "$revision" trimstack ':(glob)sim_kitting/**/*.py' | tar xf - -C "$temp"
printf '%s\n' "$revision" > "$temp/revision"
(cd "$temp" && find trimstack sim_kitting -type f -print0 | sort -z | xargs -0 sha256sum > files.sha256)
mv -T "$temp" "$dest"
printf '%s\n' "$dest"

