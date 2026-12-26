"""Build only the asynchronous NFSv3 RPC client from the pinned libnfs."""

from pathlib import Path
import shutil
import tempfile

from library_patches import apply_patches, patch_files


SOURCES = (
    "lib/init.c", "lib/libnfs.c", "lib/libnfs-zdr.c", "lib/socket.c", "lib/pdu.c",
    "mount/mount.c", "mount/libnfs-raw-mount.c",
    "portmap/portmap.c", "portmap/libnfs-raw-portmap.c",
    "nfs/nfs.c", "nfs/libnfs-raw-nfs.c",
)


def prepare(project, source, output):
    # Keep the PlatformIO download pristine. Host tests use this same RPC subset.
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        stage = Path(tmp)
        for directory in ("lib", "include", "mount", "portmap", "nfs", "nfs4"):
            for header in (source / directory).rglob("*.h"):
                dest = stage / header.relative_to(source)
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(header, dest)
        for name in SOURCES:
            shutil.copyfile(source / name, stage / name)
        apply_patches(stage, patch_files(project / "patches/libnfs"))
        shutil.copyfile(project / "third_party/libnfs-pio/nfs3.h", stage / "include/nfsc/nfs3.h")
        for path in stage.rglob("*"):
            if path.is_file():
                dest = output / path.relative_to(stage)
                if not dest.exists() or path.read_bytes() != dest.read_bytes():
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(path, dest)


def configure(env, projenv):
    project = Path(env["PROJECT_DIR"])
    source = Path(env.subst("$PROJECT_LIBDEPS_DIR/$PIOENV/libnfs"))
    output = Path(env.subst("$BUILD_DIR/generated/libnfs"))
    prepare(project, source, output)
    projenv.Append(CPPPATH=[str(output / "include")])
    env.Append(CPPPATH=[str(output / "include")])
    rpc = env.Clone()
    overlay = project / "third_party/libnfs-pio"
    rpc.Prepend(CPPPATH=[str(overlay), *(str(output / path) for path in
                                         ("lib", "include/nfsc", "mount", "portmap", "nfs", "nfs4"))])
    rpc.Append(CPPDEFINES=["HAVE_CONFIG_H"], CCFLAGS=["-include", str(overlay / "config.h"),
                                                    "-Wno-write-strings"])
    library = rpc.BuildLibrary(env.subst("$BUILD_DIR/nfs-rpc"), str(output))
    env.Prepend(LIBS=library)


if "Import" in globals():
    from SCons.Script import COMMAND_LINE_TARGETS
    Import("env", "projenv")
    if "nobuild" not in COMMAND_LINE_TARGETS:
        configure(env, projenv)
