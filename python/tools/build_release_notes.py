#!/usr/bin/env python3
"""Build release notes from an optional summary and release commits."""

from __future__ import annotations

import argparse
import html
import json
import pathlib
import re
import subprocess
import sys

from build_release import DEV_VERSION, dev_feed_url, release_notes_name, repository_url


PROJECT_DIR = pathlib.Path(__file__).resolve().parents[2]
OTA_NOTES_LIMIT = 32 * 1024
VERSION_TAG_RE = re.compile(
    r"^v(?P<major>[0-9]+)\.(?P<minor>[0-9]+)\.(?P<patch>[0-9]+)"
    r"(?P<suffix>[-+][0-9A-Za-z][0-9A-Za-z.-]*)?$"
)
IGNORED_SUBJECTS = frozenset({"sync"})
IGNORED_SUBJECT_PREFIXES = (
    "tests:",
    "agents:",
    "ci:",
    "[tests]",
    "[agents]",
    "[ci]",
)
SUBJECT_GROUP_RE = re.compile(
    r"^(?P<prefix>[A-Za-z0-9][A-Za-z0-9_. -]*):\s+(?P<summary>.+)$"
)
GROUP_LABELS = {
    "edf": "EDF",
    "shq": "SleepHQ",
    "smb": "SMB",
    "exports": "Exports",
    "reports": "Reports",
    "oximetry": "Oximetry",
    "webui": "Web UI",
    "storage": "Storage",
    "ota": "OTA",
    "wifi": "Wi-Fi",
    "uart": "UART",
    "tcp": "TCP",
    "ble": "BLE",
    "worker": "Worker",
    "cli": "CLI",
    "logging": "Logging",
    "runtime": "Runtime",
    "maintenance": "Maintenance",
    "build": "Build",
    "documentation": "Documentation",
}
GROUP_ALIASES = {
    "arb": "uart",
    "export": "exports",
    "sync": "exports",
    "sleephq": "shq",
    "parsing": "edf",
    "edf capture": "edf",
    "report": "reports",
    "report ui": "reports",
    "report prefetch": "reports",
    "oxi": "oximetry",
    "web": "webui",
    "web ui": "webui",
    "file log": "logging",
    "log": "logging",
    "loging": "logging",
    "resmed ota": "ota",
    "pio": "build",
    "docs": "documentation",
}
GROUP_PRIORITIES = {
    "edf": 0,
    "shq": 10,
    "smb": 10,
    "exports": 10,
    "reports": 20,
    "oximetry": 30,
    "webui": 40,
    "storage": 50,
    "ota": 60,
    "wifi": 70,
    "uart": 80,
    "tcp": 80,
    "ble": 90,
    "worker": 100,
    "cli": 110,
    "logging": 120,
    "runtime": 130,
    "maintenance": 140,
    "build": 150,
    "documentation": 2000,
}
UNCLASSIFIED_PRIORITY = 1000


class ReleaseNotesError(RuntimeError):
    """A release tag or its Git history cannot produce useful notes."""


def git_output(repository: pathlib.Path, *args: str) -> str:
    result = subprocess.run(
        ["git", *args],
        cwd=repository,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    if result.returncode != 0:
        detail = result.stderr.strip() or result.stdout.strip()
        raise ReleaseNotesError(
            f"git {' '.join(args)} failed: {detail or 'unknown error'}"
        )
    return result.stdout.strip()


def git_revision_exists(repository: pathlib.Path, revision: str) -> bool:
    result = subprocess.run(
        ["git", "rev-parse", "--verify", "--quiet", revision],
        cwd=repository,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )
    return result.returncode == 0


def validate_release_tag(repository: pathlib.Path, tag: str) -> None:
    if not VERSION_TAG_RE.fullmatch(tag):
        raise ReleaseNotesError(
            f"release tag does not match vN.N.N[-suffix]: {tag}"
        )

    if not git_revision_exists(repository, f"refs/tags/{tag}^{{commit}}"):
        raise ReleaseNotesError(f"release tag does not exist: {tag}")


def release_version_key(tag: str) -> tuple[object, ...]:
    match = VERSION_TAG_RE.fullmatch(tag)
    if match is None:
        raise ReleaseNotesError(f"invalid release tag: {tag}")

    suffix = match.group("suffix")
    suffix_parts = ()
    if suffix:
        suffix_parts = tuple(
            (0, int(part)) if part.isdigit() else (1, part.casefold())
            for part in re.findall(r"[0-9]+|[A-Za-z]+", suffix[1:])
        )

    return (
        int(match.group("major")),
        int(match.group("minor")),
        int(match.group("patch")),
        0 if suffix else 1,
        suffix_parts,
    )


def previous_release_tag(repository: pathlib.Path, tag: str) -> str | None:
    reachable = git_output(
        repository, "tag", "--merged", f"refs/tags/{tag}^{{commit}}"
    ).splitlines()
    current_version = release_version_key(tag)
    candidates = [
        candidate
        for candidate in reachable
        if (
            candidate != tag
            and VERSION_TAG_RE.fullmatch(candidate)
            and release_version_key(candidate) < current_version
        )
    ]
    if not candidates:
        return None

    return max(candidates, key=lambda candidate: (
        release_version_key(candidate), candidate
    ))


def release_subjects(
    repository: pathlib.Path, tag: str, previous_tag: str | None
) -> list[str]:
    revision_range = f"{previous_tag}..{tag}" if previous_tag else tag
    subjects = git_output(
        repository,
        "log",
        "--no-merges",
        "--reverse",
        "--format=%s",
        revision_range,
    ).splitlines()

    included = []
    for subject in subjects:
        subject = subject.strip()
        normalized = subject.casefold()
        if not subject or normalized in IGNORED_SUBJECTS:
            continue
        if normalized.startswith(IGNORED_SUBJECT_PREFIXES):
            continue
        included.append(subject)
    return included


def manual_notes(
    repository: pathlib.Path, notes_directory: pathlib.Path, tag: str
) -> str:
    directory = (
        notes_directory
        if notes_directory.is_absolute()
        else repository / notes_directory
    )
    path = directory / f"{tag}.md"
    if not path.exists():
        return ""
    if not path.is_file():
        raise ReleaseNotesError(f"manual release notes are not a file: {path}")
    return path.read_text(encoding="utf-8").strip()


def normalize_group_name(value: str) -> str:
    value = value.casefold().replace("_", " ").replace("-", " ")
    return " ".join(value.split())


def classify_group(prefix: str) -> tuple[str, int]:
    parts = [normalize_group_name(part) for part in prefix.split(".")]
    combined = " ".join(parts)
    if combined in GROUP_ALIASES:
        canonical = GROUP_ALIASES[combined]
        return GROUP_LABELS[canonical], GROUP_PRIORITIES[canonical]

    labels = []
    priority = UNCLASSIFIED_PRIORITY
    for index, part in enumerate(parts):
        canonical = GROUP_ALIASES.get(part, part)
        labels.append(GROUP_LABELS.get(canonical, part.title()))
        if index == 0:
            priority = GROUP_PRIORITIES.get(
                canonical, UNCLASSIFIED_PRIORITY
            )
    return " / ".join(labels), priority


def group_subjects(subjects: list[str]) -> list[tuple[str, list[str]]]:
    groups: dict[str, list[str]] = {}
    sort_keys: dict[str, tuple[int, int]] = {}
    for subject_index, subject in enumerate(subjects):
        match = SUBJECT_GROUP_RE.fullmatch(subject)
        if match is None:
            label = "Other changes"
            priority = UNCLASSIFIED_PRIORITY
            summary = subject
        else:
            label, priority = classify_group(match.group("prefix"))
            summary = match.group("summary")

        if label not in groups:
            groups[label] = []
            sort_keys[label] = (priority, subject_index)
        groups[label].append(summary)

    ordered = sorted(
        groups.items(),
        key=lambda item: sort_keys[item[0]],
    )
    return ordered


def render_release_notes(
    previous_tag: str | None, subjects: list[str], preface: str = ""
) -> str:
    if not subjects:
        if preface:
            return preface + "\n"
        raise ReleaseNotesError(
            "no release changes remain after filtering repository-only commits"
        )

    if preface:
        title = f"Detailed changes since {previous_tag}" if previous_tag else "Detailed changes"
        lines = [preface, "", "<details>", f"<summary>{title}</summary>"]
        level = "####"
    else:
        lines = [f"## Changes since {previous_tag}" if previous_tag else "## Initial release"]
        level = "###"
    for label, entries in group_subjects(subjects):
        lines.extend(("", f"{level} {label}", ""))
        for entry in entries:
            # A commit title mentioning </details> must not close the list.
            lines.append("- " + (html.escape(entry, quote=False) if preface else entry))
    if preface:
        lines.extend(("", "</details>"))
    return "\n".join(lines) + "\n"


def build_release_notes(
    repository: pathlib.Path, tag: str, notes_directory: pathlib.Path
) -> tuple[str, str | None, str]:
    repository = repository.resolve()
    validate_release_tag(repository, tag)

    previous_tag = previous_release_tag(repository, tag)
    subjects = release_subjects(repository, tag, previous_tag)
    preface = manual_notes(repository, notes_directory, tag)
    return render_release_notes(previous_tag, subjects, preface), previous_tag, preface


def development_notes(repository: pathlib.Path, baseline: str) -> str:
    changes = release_subjects(repository, "HEAD", baseline)
    label = baseline if VERSION_TAG_RE.fullmatch(baseline) else "the previous development build"
    if not changes:
        return f"No changes listed since {label}.\n"
    return render_release_notes(label, changes)


def linked_ota_notes(data: bytes, full_url: str) -> bytes:
    footer = f"Full changelog at <{full_url}>\n".encode("utf-8")
    budget = OTA_NOTES_LIMIT - len(footer) - 2
    if len(data) > budget:
        # Keep whole list entries, including continuation lines, and whole paragraphs.
        end = 0
        for boundary in re.finditer(rb"\n(?=- |\n)", data):
            if boundary.start() > budget:
                break
            end = boundary.start()
        data = data[:end].rstrip()
        while data.rpartition(b"\n")[2].startswith(b"#"):
            data = data.rpartition(b"\n")[0].rstrip()
    return data + b"\n\n" + footer if data else footer


def write_ota_notes(path: pathlib.Path, notes: str, tag: str | None, *, preface: str = "") -> None:
    manifest = json.loads(path.read_bytes())
    version = "v" + manifest["version"]
    asset = release_notes_name(version)
    if manifest["release_notes_url"] != asset or (tag and tag != version):
        raise ReleaseNotesError(f"release notes do not match {path}")
    if not tag and not DEV_VERSION.fullmatch(version):
        raise ReleaseNotesError(f"invalid development version: {version}")

    data = (preface or notes).encode("utf-8")
    if preface or len(data) > OTA_NOTES_LIMIT:
        full_url = f"{repository_url()}/releases/tag/{tag}" if tag else dev_feed_url(f"{version}/")
        data = linked_ota_notes(data, full_url)
    (path.parent / asset).write_bytes(data)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("tag", nargs="?", help="release tag to describe")
    source.add_argument("--dev-since", metavar="REV", help="describe changes from REV to HEAD")
    parser.add_argument("--ota-manifest", type=pathlib.Path,
                        help="also write the bounded device description named by this manifest")
    parser.add_argument(
        "--output",
        required=True,
        type=pathlib.Path,
        help="Markdown file to write",
    )
    parser.add_argument(
        "--notes-dir",
        type=pathlib.Path,
        default=pathlib.Path("docs/releases"),
        help="optional directory containing <tag>.md release prefaces",
    )
    parser.add_argument(
        "--repository",
        type=pathlib.Path,
        default=PROJECT_DIR,
        help=argparse.SUPPRESS,
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        if args.dev_since:
            previous_tag = args.dev_since
            notes = development_notes(args.repository, previous_tag)
            preface = ""
        else:
            notes, previous_tag, preface = build_release_notes(
                args.repository, args.tag, args.notes_dir
            )
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(notes, encoding="utf-8")
        if args.ota_manifest:
            write_ota_notes(args.ota_manifest, notes, args.tag, preface=preface)
    except (OSError, ValueError, ReleaseNotesError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    baseline = previous_tag or "initial release"
    print(f"release notes for {args.tag or 'HEAD'} use baseline {baseline}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
