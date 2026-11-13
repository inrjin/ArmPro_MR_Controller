#!/usr/bin/env python3
"""Fetch pinned official ArmPi-FPV sources and verified manufacturer chassis CAD."""

import argparse
import hashlib
from html.parser import HTMLParser
import json
from pathlib import Path, PurePosixPath
import shutil
import tempfile
import urllib.parse
import urllib.request


HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
ARM = json.loads((HERE / "arm_sources.json").read_text(encoding="utf-8"))
CHASSIS = json.loads((HERE / "chassis_reference.json").read_text(encoding="utf-8"))
PACKAGE = "src/armpi_fpv_descrption"


def relative_arm_path(entry):
    path = PurePosixPath(entry["path"])
    if path.is_absolute() or ".." in path.parts:
        raise ValueError("Unsafe upstream asset path")
    return Path(*path.relative_to(PACKAGE).parts)


def verify_file(path, expected, step=False):
    path = Path(path)
    size = path.stat().st_size
    if size != expected["bytes"]:
        raise ValueError("Unexpected size for %s: %d != %d" % (path.name, size, expected["bytes"]))
    sha = hashlib.sha256()
    blob = hashlib.sha1(("blob %d\0" % size).encode("ascii"))
    with path.open("rb") as stream:
        first = stream.read(4096)
        if step and not first.lstrip().startswith(b"ISO-10303-21;"):
            raise ValueError("Not a STEP file (HTML/login/error pages are not accepted): " + path.name)
        sha.update(first)
        blob.update(first)
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            sha.update(chunk)
            blob.update(chunk)
    if sha.hexdigest() != expected["sha256"]:
        raise ValueError("SHA-256 mismatch for " + path.name + "; changed sources need explicit review")
    if "git_blob_sha1" in expected and blob.hexdigest() != expected["git_blob_sha1"]:
        raise ValueError("Git blob mismatch for " + path.name)
    return {"bytes": size, "sha256": sha.hexdigest(), "git_blob_sha1": blob.hexdigest()}


class PublicConfirmation(HTMLParser):
    def __init__(self):
        super().__init__()
        self.action = None
        self.fields = {}
        self.inside = False

    def handle_starttag(self, tag, attrs):
        values = dict(attrs)
        if tag == "form" and self.action is None:
            action = values.get("action", "")
            parsed = urllib.parse.urlparse(action)
            if parsed.scheme == "https" and parsed.hostname == "drive.usercontent.google.com" and parsed.path == "/download":
                self.action = action
                self.inside = True
        elif tag == "input" and self.inside and values.get("type") == "hidden":
            name = values.get("name")
            if name in ("id", "export", "confirm", "uuid", "at"):
                self.fields[name] = values.get("value", "")

    def handle_endtag(self, tag):
        if tag == "form":
            self.inside = False


def download_verified(url, destination, expected, step=False):
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        for attempt in range(2):
            request = urllib.request.Request(url, headers={"User-Agent": "ArmPi-local-asset-pipeline/1"})
            with urllib.request.urlopen(request, timeout=60) as response:
                if urllib.parse.urlparse(response.geturl()).hostname == "accounts.google.com":
                    raise ValueError("Source requires sign-in; use --chassis-source-file instead")
                first = response.read(4096)
                if step and not first.lstrip().startswith(b"ISO-10303-21;"):
                    html = first + response.read(1024 * 1024)
                    confirmation = PublicConfirmation()
                    confirmation.feed(html.decode("utf-8", errors="replace"))
                    if attempt == 0 and confirmation.action and confirmation.fields.get("id") == CHASSIS["file_id"]:
                        url = confirmation.action + "?" + urllib.parse.urlencode(confirmation.fields)
                        continue
                    raise ValueError("STEP download returned HTML or an error. No access restriction is bypassed; use --chassis-source-file.")
                with tempfile.NamedTemporaryFile(prefix=destination.name + ".", suffix=".part", dir=destination.parent, delete=False) as output:
                    temporary = Path(output.name)
                    output.write(first)
                    count = len(first)
                    for chunk in iter(lambda: response.read(1024 * 1024), b""):
                        count += len(chunk)
                        if count > expected["bytes"]:
                            raise ValueError("Download exceeds pinned source size")
                        output.write(chunk)
            verify_file(temporary, expected, step)
            temporary.replace(destination)
            temporary = None
            return
        raise ValueError("Public download confirmation did not produce the pinned source")
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def copy_verified(source, destination, expected, step=False):
    verify_file(source, expected, step)
    destination = Path(destination)
    if destination.is_file():
        verify_file(destination, expected, step)
        return
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(prefix=destination.name + ".", suffix=".part", dir=destination.parent, delete=False) as stream:
        temporary = Path(stream.name)
    try:
        shutil.copyfile(source, temporary)
        verify_file(temporary, expected, step)
        temporary.replace(destination)
    finally:
        if temporary.exists():
            temporary.unlink()


def acquire(cache, output, expected, source=None, verify_only=False, step=False):
    if cache.is_file():
        verify_file(cache, expected, step)
    elif source is not None:
        if verify_only:
            verify_file(source, expected, step)
            return
        copy_verified(source, cache, expected, step)
    elif output.is_file():
        if verify_only:
            verify_file(output, expected, step)
            return
        copy_verified(output, cache, expected, step)
    elif verify_only:
        raise ValueError("Missing cached source: " + str(cache))
    else:
        download_verified(expected["source_url"], cache, expected, step)
    if output.is_file():
        verify_file(output, expected, step)
    elif not verify_only:
        copy_verified(cache, output, expected, step)


def fetch(output, cache_dir, arm_source_dir=None, chassis_source_file=None, verify_only=False):
    output, cache_dir = Path(output), Path(cache_dir)
    for item in ARM["files"]:
        relative = relative_arm_path(item)
        source = Path(arm_source_dir) / relative if arm_source_dir else None
        acquire(cache_dir / "arm" / ARM["commit"] / "armpi_fpv_descrption" / relative,
                output / "arm/armpi_fpv_descrption" / relative, item, source, verify_only)
    acquire(cache_dir / "chassis" / (CHASSIS["sha256"] + ".stp"),
            output / "chassis/Mecanum-Wheel_Chassis.stp", CHASSIS,
            Path(chassis_source_file) if chassis_source_file else None, verify_only, True)
    manifest = {
        "schema_version": 1,
        "arm": {"repository": ARM["repository"], "commit": ARM["commit"], "original_units": "metres",
                "source_directory": "arm/armpi_fpv_descrption", "declared_package": "armpi_fpv_description",
                "directory_spelling_preserved": "armpi_fpv_descrption", "declared_license": "BSD", "files": ARM["files"]},
        "chassis": dict(CHASSIS, source_file="chassis/Mecanum-Wheel_Chassis.stp"),
        "publication": "No remote publication or redistribution performed; CAD license remains unconfirmed",
        "conversion": "See generated/ASSET_SOURCES.json after conversion"
    }
    if not verify_only:
        (output / "ASSET_SOURCES.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return {"verified_arm_files": len(ARM["files"]), "verified_arm_bytes": sum(x["bytes"] for x in ARM["files"]),
            "verified_chassis_bytes": CHASSIS["bytes"], "verify_only": verify_only}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=REPO / ".local/robot_assets/source")
    parser.add_argument("--cache-dir", type=Path, default=REPO / ".local/robot_assets/cache")
    parser.add_argument("--verify-only", action="store_true")
    parser.add_argument("--arm-source-dir", type=Path, help="Existing official armpi_fpv_descrption directory")
    parser.add_argument("--chassis-source-file", type=Path, help="Existing manufacturer STEP; must match pinned hash")
    args = parser.parse_args()
    try:
        print(json.dumps(fetch(args.output, args.cache_dir, args.arm_source_dir, args.chassis_source_file, args.verify_only)))
    except (OSError, ValueError) as error:
        parser.exit(1, "Asset verification failed: %s\n" % error)


if __name__ == "__main__":
    main()
