"""Archive and restore one recording as byte-exact volumes using only Python's standard library."""

import hashlib
import json
import re
import tempfile
import zipfile
from pathlib import Path

SPLIT_ABOVE_BYTES = 18 * 1024**3 // 10
DEFAULT_VOLUME_BYTES = 1024**3
BUFFER = 1024**2


def _digest(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(BUFFER), b""):
            digest.update(block)
    return digest.hexdigest()


def restore(manifest, output=None):
    """Join the downloaded volumes, verifying each one and the original movie."""
    manifest = Path(manifest)
    recipe = json.loads(manifest.read_text(encoding="utf8"))
    movie = recipe["movie"]
    if recipe["format"] != 1 or not re.fullmatch(r"[0-9a-f]{64}", movie["sha256"]):
        raise ValueError("Unrecognized recording manifest")
    if not re.fullmatch(r"restored-[0-9a-f]{16}\.[a-z0-9]{1,8}", movie["name"]):
        raise ValueError("Invalid output filename")
    output = Path(output) if output is not None else manifest.parent / movie["name"]
    full_hash = hashlib.sha256()
    total = 0
    # Reject an existing destination and remove incomplete output on any error.
    with output.open("xb") as dest:
        try:
            for part in recipe["volumes"]:
                name = part["name"]
                if not re.fullmatch(r"recording-[0-9a-f]{64}-[0-9]+\.part[0-9]+", name):
                    raise ValueError("Invalid volume filename")
                volume_hash = hashlib.sha256()
                size = 0
                with (manifest.parent / name).open("rb") as source:
                    for block in iter(lambda: source.read(BUFFER), b""):
                        size += len(block)
                        full_hash.update(block)
                        volume_hash.update(block)
                        dest.write(block)
                if size != part["bytes"] or volume_hash.hexdigest() != part["sha256"]:
                    raise ValueError("Damaged or incorrect volume: " + name)
                total += size
            if total != movie["bytes"] or full_hash.hexdigest() != movie["sha256"]:
                raise ValueError("Restored movie failed verification")
            dest.flush()
        except BaseException:
            # Windows requires closing the file handle before removing its file.
            dest.close()
            output.unlink(missing_ok=True)
            raise
    return output


def archive_large_movie(
    source,
    logical_name,
    expected_sha256,
    assets_dir,
    *,
    volume_bytes=DEFAULT_VOLUME_BYTES,
    download_base=None,
):
    """Return (release asset paths, catalog location) for one oversized file."""
    source, assets_dir = Path(source), Path(assets_dir)
    if not re.fullmatch(r"[0-9a-f]{64}", expected_sha256):
        raise ValueError("Expected a complete SHA-256 fingerprint")
    if not isinstance(volume_bytes, int) or not 1 <= volume_bytes <= SPLIT_ABOVE_BYTES:
        raise ValueError("Volume size exceeds the allowed range")
    suffix = Path(logical_name).suffix.lower()
    suffix = suffix if re.fullmatch(r"\.[a-z0-9]{1,8}", suffix) else ".bin"
    restored_name = "restored-" + expected_sha256[:16] + suffix
    prefix = f"recording-{expected_sha256}-{volume_bytes}"
    assets_dir.mkdir(parents=True, exist_ok=True)
    full_hash = hashlib.sha256()
    total = 0
    parts = []
    with tempfile.TemporaryDirectory(dir=assets_dir) as staging:
        work = Path(staging)
        with source.open("rb") as src:
            while block := src.read(min(BUFFER, volume_bytes)):
                name = f"{prefix}.part{len(parts) + 1:04d}"
                size = 0
                part_hash = hashlib.sha256()
                with (work / name).open("xb") as dst:
                    while block:
                        dst.write(block)
                        full_hash.update(block)
                        part_hash.update(block)
                        size += len(block)
                        if size == volume_bytes:
                            break
                        block = src.read(min(BUFFER, volume_bytes - size))
                parts.append(dict(name=name, bytes=size, sha256=part_hash.hexdigest()))
                total += size
        if full_hash.hexdigest() != expected_sha256 or not parts:
            raise ValueError("Recording is empty or changed before capture")
        recipe = dict(
            format=1,
            movie=dict(name=restored_name, bytes=total, sha256=expected_sha256),
            volumes=parts,
        )
        downloads = [
            f"{download_base.rstrip('/')}/{part['name']}"
            if download_base
            else part["name"]
            for part in parts
        ]
        readme = "\n".join(
            [
                "Restore the recording",
                "",
                "1. Unzip this kit. Download every volume listed below into the folder containing restore.py.",
                "2. Run python3 restore.py on macOS or Linux, or py restore.py on Windows.",
                f"3. Open {restored_name}. You can rename it after verification.",
                "",
                f"The restored file is {total:,} bytes. Its SHA-256 is {expected_sha256}.",
                "The script checks the size and SHA-256 of each volume and of the restored recording.",
                "Individual checksums are in volumes.json.",
                "",
                *downloads,
                "",
            ]
        )
        kit = f"{prefix}-restore.zip"
        with zipfile.ZipFile(work / kit, "x") as archive:
            for name, data in (
                ("README.txt", readme.encode("utf8")),
                ("volumes.json", (json.dumps(recipe, indent=2) + "\n").encode("utf8")),
                ("restore.py", Path(__file__).read_bytes()),
            ):
                archive.writestr(
                    zipfile.ZipInfo(name), data, compress_type=zipfile.ZIP_DEFLATED
                )
        names = [part["name"] for part in parts] + [kit]
        # Each rename makes a complete asset visible. The restore kit goes last.
        # An interrupted run can adopt any already-authenticated volumes on retry.
        for name in names:
            existing = assets_dir / name
            if existing.exists() and _digest(existing) != _digest(work / name):
                raise FileExistsError(f"Existing asset differs: {name}")
        for name in names:
            if not (assets_dir / name).exists():
                (work / name).replace(assets_dir / name)
    return [assets_dir / name for name in names], dict(asset=kit, member="README.txt")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(
        description="Verify and join all parts of a simulation recording."
    )
    parser.add_argument(
        "--manifest", type=Path, default=Path(__file__).with_name("volumes.json")
    )
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    print("Verified recording saved to", restore(args.manifest, args.output))
