"""Choose the next OTA development version or carry the published build forward."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
from time import time_ns
from urllib.error import HTTPError
from urllib.request import urlopen

from build_release import (
    DEV_VERSION, MANIFEST_FILENAME, MANIFEST_SCHEMA, PROJECT_DIR,
    artifact_stem, dev_feed_url, git_output, release_notes_name,
)


def download(name: str) -> bytes:
    with urlopen(f"{dev_feed_url(name)}?run={time_ns()}", timeout=60) as response:
        return response.read()


def published_build() -> dict | None:
    try:
        data = download(MANIFEST_FILENAME)
    except HTTPError as error:
        if error.code != 404:
            raise
        # A partial deployment must not silently restart version numbering.
        try:
            download("RELEASE_NOTES.md")
        except HTTPError as notes_error:
            if notes_error.code == 404:
                return None
            raise
        raise ValueError("published development manifest is missing") from error

    manifest = json.loads(data)
    version = "v" + manifest["version"]
    if (manifest["schema"] != MANIFEST_SCHEMA or manifest["product"] != "airbridge"
            or not DEV_VERSION.fullmatch(version)
            or not re.fullmatch(r"[a-f0-9]{40}", manifest["source_commit"])
            or manifest["release_notes_url"] != release_notes_name(version)
            or not manifest["targets"] or "migrate_url" in manifest):
        raise ValueError("invalid development manifest")
    return manifest


def next_build(stable: str, previous: dict | None) -> tuple[str, str] | None:
    match = re.fullmatch(r"v([0-9]+\.[0-9]+)\.([0-9]+)", stable)
    if not match:
        raise ValueError(f"expected a stable release tag, got {stable!r}")

    baseline = stable
    number = 1
    if previous:
        commit = previous["source_commit"]
        if git_output("rev-parse", "HEAD") == commit:
            return None
        number += int(DEV_VERSION.fullmatch("v" + previous["version"])[1])
        if subprocess.run(
            ["git", "merge-base", "--is-ancestor", commit, "HEAD"],
            cwd=PROJECT_DIR, stderr=subprocess.DEVNULL,
        ).returncode == 0:
            baseline = commit
    return f"v{match[1]}.{int(match[2]) + 1}-dev.{number}", baseline


def restore(manifest: dict, output: Path) -> None:
    version = "v" + manifest["version"]
    output.mkdir(parents=True, exist_ok=False)
    for target, artifacts in manifest["targets"].items():
        image = artifacts["zlib"]
        name = f"{artifact_stem(version, target)}.bin.zlib"
        if image["url"] != name or set(artifacts) != {"zlib"}:
            raise ValueError(f"unexpected development artifact for {target}")
        data = download(name)
        if len(data) != image["size"] or hashlib.sha256(data).hexdigest() != image["sha256"]:
            raise ValueError(f"incomplete development image: {name}")
        (output / name).write_bytes(data)

    notes = manifest["release_notes_url"]
    (output / notes).write_bytes(download(notes))
    (output / "RELEASE_NOTES.md").write_bytes(download("RELEASE_NOTES.md"))
    (output / MANIFEST_FILENAME).write_text(json.dumps(manifest, indent=2) + "\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--next", metavar="STABLE_TAG", dest="stable")
    action.add_argument("--restore", metavar="DIR", type=Path)
    args = parser.parse_args()
    previous = published_build()
    if args.stable:
        build = next_build(args.stable, previous)
        if build:
            version, baseline = build
            print(f"version={version}")
            print(f"baseline={baseline}")
    elif previous:
        restore(previous, args.restore)


if __name__ == "__main__":
    main()
