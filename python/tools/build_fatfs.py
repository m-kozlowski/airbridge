"""Compile the pinned FatFs core with alias detachment; keep SDK adapters."""
from pathlib import Path
import hashlib
import shutil

from library_patches import apply_patches, patch_files


# Source verified byte-for-byte against Espressif SDK commit 87912cd291:
# components/fatfs/src/ff.c, SHA256
# b6511bc0102f42b941897cd9f96f75206b6851fedbebc6dcb17c220cb1d4bede.
HEADERS = {
    'ff.h': '7bae240d9934c35599b1e49431b6bec65a7269d09284aca40191c8c5fd3be475',
    'ffconf.h': '9d3a18bd5f23b9bfc6b38668d1da59274c280d22b86d281c58d441da60942fd5',
}


def configure(env):
    definitions = dict(item for item in env["CPPDEFINES"] if isinstance(item, (tuple, list)))
    if not any(str(definitions.get(name)) == "1" for name in
               ("AB_STORAGE_SDMMC_ENABLED", "AB_STORAGE_SPI_SD_ENABLED")):
        return
    project = Path(env["PROJECT_DIR"])
    sdk = Path(env.PioPlatform().get_package_dir("framework-arduinoespressif32-libs"))
    target = env.BoardConfig().get("build.mcu")
    headers = sdk / target / "include/fatfs/src"
    for name, expected in HEADERS.items():
        if hashlib.sha256((headers / name).read_bytes()).hexdigest() != expected:
            raise RuntimeError("Review the FatFs patch and ABI after this SDK change: " + name)
    generated = Path(env.subst("$BUILD_DIR")) / "generated/fatfs"
    generated.mkdir(parents=True, exist_ok=True)
    # Build from a private generated copy, never modify the installed SDK.
    # The original libfatfs.a still supplies diskio/VFS; its ff.c.o is not
    # extracted because this object supplies the complete FatFs core.
    import tempfile
    with tempfile.TemporaryDirectory(dir=generated.parent) as temporary:
        staging = Path(temporary)
        shutil.copyfile(project / "third_party/fatfs/ff.c", staging / "ff.c")
        apply_patches(staging, patch_files(project / "patches/fatfs"))
        content = (staging / "ff.c").read_bytes()
    output = generated / "ff.c"
    if not output.exists() or output.read_bytes() != content:
        output.write_bytes(content)
    core_env = env.Clone()
    core_env.AppendUnique(CPPPATH=[str(project / "include")])
    core = core_env.BuildLibrary(env.subst("$BUILD_DIR/fatfs-core"), str(generated))
    env.Prepend(LIBS=core)


if "Import" in globals():
    from SCons.Script import COMMAND_LINE_TARGETS
    Import("env")
    if "nobuild" not in COMMAND_LINE_TARGETS:
        configure(env)
