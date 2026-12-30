"""Build the AirBridge site and first-install images from one stable release."""

import argparse
from html import escape
import json
import os
from pathlib import Path
import re
import shutil
from string import Template
from urllib.parse import urljoin
import zipfile

from markdown_it import MarkdownIt

from build_release import (
    DEV_FEED_PATH, DEV_VERSION, MANIFEST_FILENAME, MANIFEST_SCHEMA, PROJECT_DIR, RELEASE_BOARDS,
    artifact_stem, manifest_version, release_notes_name, repository_url, validate_esp32_image,
)


PAGES = PROJECT_DIR / "pages"


def write_page(output: Path, directory: Path, layout: Template, *, page: str, **fields: str) -> None:
    root = Path(os.path.relpath(output, start=directory)).as_posix() + "/"
    current = ' aria-current="page"' if page == "install" else ""
    html = layout.substitute(root=root, current=current, page=page, **fields)
    (directory / "index.html").write_text(html, encoding="utf-8")


def home_content(repo: str, assets: Path) -> str:
    readme = (PROJECT_DIR / "README.md").read_text(encoding="utf-8")
    blocks = re.split(r"<!-- pages:home:(start|end) -->", readme)
    if blocks[1::2] != ["start", "end"] or not blocks[2].strip():
        raise ValueError("expected one pages:home section in README.md")

    lead, _, body = blocks[2].strip().partition("\n\n")
    markdown = MarkdownIt("commonmark", {"html": False})
    tokens = markdown.parse(f"# {lead}\n\n{body}")
    for block in tokens:
        for token in block.children or ():
            if token.type == "link_open":
                href = token.attrGet("href")
                if not href.startswith("#"):
                    token.attrSet("href", urljoin(f"{repo}/blob/HEAD/", href))
            elif token.type == "image":
                source = (PROJECT_DIR / token.attrGet("src")).resolve()
                relative = source.relative_to((PROJECT_DIR / "docs").resolve())
                dest = assets / relative
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(source, dest)
                token.attrSet("src", f"assets/{relative.as_posix()}")
    return markdown.renderer.render(tokens, markdown.options, {})


def install_profile(
    release_dir: Path, images: Path, tag: str, target: str, download: str
) -> str:
    board = RELEASE_BOARDS[target]
    stem = artifact_stem(tag, target) + "-initial"
    image = images / f"{stem}.bin"
    with zipfile.ZipFile(release_dir / f"{stem}.zip") as archive:
        image.write_bytes(archive.read(image.name))
    # The factory image includes padding up to the original ESP32 bootloader.
    validate_esp32_image(image, offset=0x1000 if board.chip == "ESP32" else 0)

    manifest = {
        "name": f"AirBridge · {board.label}",
        "version": tag,
        "new_install_improv_wait_time": 0,
        "builds": [{"chipFamily": board.chip, "parts": [{"path": image.name, "offset": 0}]}],
    }
    (images / f"{target}.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return (f'<option value="{tag}/{target}.json" data-zip="{download}{stem}.zip">'
            f'{escape(board.label)}</option>')


def publish_stable(release_dir: Path, ota: Path, tag: str) -> None:
    manifest = json.loads((release_dir / MANIFEST_FILENAME).read_bytes())
    notes = release_notes_name(tag)
    if (manifest["schema"] != MANIFEST_SCHEMA or manifest["product"] != "airbridge"
            or manifest["version"] != manifest_version(tag)
            or manifest["release_notes_url"] != notes
            or manifest["targets"].keys() != RELEASE_BOARDS.keys()):
        raise ValueError(f"incomplete or mismatched release for {tag}")

    ota.mkdir()
    for target, artifacts in manifest["targets"].items():
        for kind, suffix in (("raw", ".bin"), ("zlib", ".bin.zlib")):
            name = artifact_stem(tag, target) + suffix
            image = release_dir / name
            if artifacts[kind]["url"] != name or image.stat().st_size != artifacts[kind]["size"]:
                raise ValueError(f"release image does not match manifest: {name}")
            shutil.copyfile(image, ota / name)

    shutil.copyfile(release_dir / notes, ota / notes)
    shutil.copyfile(release_dir / MANIFEST_FILENAME, ota / MANIFEST_FILENAME)


def publish_dev(source: Path, output: Path, layout: Template, repo: str) -> None:
    manifest = json.loads((source / MANIFEST_FILENAME).read_bytes())
    version = "v" + manifest["version"]
    if not DEV_VERSION.fullmatch(version):
        raise ValueError(f"invalid development version: {version}")
    dest = output / DEV_FEED_PATH
    shutil.copytree(source, dest)
    full = (source / "RELEASE_NOTES.md").read_text(encoding="utf-8")
    if full == (source / release_notes_name(version)).read_text(encoding="utf-8"):
        return

    # Development builds have no GitHub release page for the full changelog.
    changelog = dest / version
    changelog.mkdir()
    markdown = MarkdownIt("commonmark", {"html": False}).disable("image")
    write_page(
        output, changelog, layout, page="changes", repo=repo, tag=version,
        release=f"{repo}/commit/{manifest['source_commit']}",
        title=f"AirBridge {version}", content=f"<h1>AirBridge {version}</h1>" + markdown.render(full),
    )


def build(tag: str, release_dir: Path, esp_web_tools: Path, output: Path,
          dev_dir: Path | None = None) -> None:
    if manifest_version(tag) == tag:
        raise ValueError(f"invalid release tag: {tag!r}")
    repo = repository_url()
    download = f"{repo}/releases/download/{tag}/"
    output.mkdir(parents=True, exist_ok=False)
    publish_stable(release_dir, output / "ota", tag)

    assets = output / "assets"
    assets.mkdir()
    for icon in ("favicon.ico", "favicon.svg", "apple-touch-icon.png"):
        shutil.copyfile(PROJECT_DIR / "www/icons" / icon, output / icon)
    for logo in ("airbridge-logo-dark-bg.svg", "airbridge-logo-light-bg.svg"):
        shutil.copyfile(PROJECT_DIR / "docs/branding" / logo, assets / logo)
    shutil.copyfile(PAGES / "site.css", assets / "site.css")

    install = output / "install"
    images = install / tag
    images.mkdir(parents=True)
    shutil.copytree(esp_web_tools / "dist/web", install / "esp-web-tools")
    shutil.copyfile(esp_web_tools / "LICENSE", install / "esp-web-tools/LICENSE")
    shutil.copyfile(PAGES / "install.js", install / "install.js")
    targets = sorted(RELEASE_BOARDS, key=lambda target: RELEASE_BOARDS[target].installer_order)
    options = "\n".join(
        install_profile(release_dir, images, tag, target, download) for target in targets
    )

    layout = Template((PAGES / "layout.html").read_text(encoding="utf-8"))
    if dev_dir is not None and dev_dir.exists():
        publish_dev(dev_dir, output, layout, repo)

    links = {"repo": repo, "release": f"{repo}/releases/tag/{tag}", "tag": tag}
    installer = Template((PAGES / "install.html").read_text(encoding="utf-8"))
    write_page(
        output, install, layout, **links, title="USB installer · AirBridge", page="install",
        content=installer.substitute(**links, options=options),
    )
    write_page(
        output, output, layout, **links, title="AirBridge · ResMed AirSense 10", page="home",
        content=home_content(repo, assets),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", required=True)
    parser.add_argument("--release-dir", type=Path, required=True)
    parser.add_argument("--dev-dir", type=Path)
    parser.add_argument("--esp-web-tools", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    try:
        build(**vars(parser.parse_args()))
    except ValueError as exc:
        parser.error(str(exc))
