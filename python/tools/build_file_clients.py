"""Build the pinned SMB and NFS clients for boards with SD storage."""

from pathlib import Path
import shutil
import tempfile

from library_patches import apply_patches, patch_files


NFS_SOURCES = (
    "lib/init.c", "lib/libnfs.c", "lib/libnfs-zdr.c", "lib/socket.c", "lib/pdu.c",
    "mount/mount.c", "mount/libnfs-raw-mount.c",
    "portmap/portmap.c", "portmap/libnfs-raw-portmap.c",
    "nfs/nfs.c", "nfs/libnfs-raw-nfs.c",
)


def prepare_nfs(project, source, output):
    # Keep the PlatformIO download pristine. Host tests use this same RPC subset.
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        stage = Path(tmp)
        for directory in ("lib", "include", "mount", "portmap", "nfs", "nfs4"):
            for header in (source / directory).rglob("*.h"):
                dest = stage / header.relative_to(source)
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(header, dest)
        for name in NFS_SOURCES:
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
    dependencies = Path(env.subst("$PROJECT_LIBDEPS_DIR/$PIOENV"))
    smb_source = dependencies / "libsmb2"
    nfs_source = Path(env.subst("$BUILD_DIR/generated/libnfs"))
    prepare_nfs(project, dependencies / "libnfs", nfs_source)

    # Each client needs its own slist.h and allocator overrides.
    smb = env.Clone()
    smb.Prepend(CPPPATH=[str(smb_source / path) for path in
                         ("include", "include/smb2", "include/esp", "lib")])
    smb.Append(
        CPPDEFINES=["HAVE_CONFIG_H", "NEED_READV", "NEED_WRITEV", "NEED_GETLOGIN_R",
                    "NEED_RANDOM", "NEED_SRANDOM", ("_U_", "")],
        CCFLAGS=["-Wno-implicit-function-declaration", "-Wno-builtin-declaration-mismatch",
                 "-include", str(project / "third_party/libsmb2-pio/esp_compat_wrapper.h")],
    )
    smb_library = smb.BuildLibrary(env.subst("$BUILD_DIR/smb2"), str(smb_source / "lib"),
                                   src_filter="+<*.c>")

    rpc = env.Clone()
    overlay = project / "third_party/libnfs-pio"
    rpc.Prepend(CPPPATH=[str(overlay), *(str(nfs_source / path) for path in
                         ("lib", "include", "include/nfsc", "mount", "portmap", "nfs", "nfs4"))])
    rpc.Append(CPPDEFINES=["HAVE_CONFIG_H"], CCFLAGS=["-include", str(overlay / "config.h"),
                                                    "-Wno-write-strings"])
    rpc_library = rpc.BuildLibrary(env.subst("$BUILD_DIR/nfs-rpc"), str(nfs_source))

    projenv.Append(CPPPATH=[str(smb_source / "include"), str(nfs_source / "include")])
    env.Prepend(LIBS=smb_library + rpc_library)


if "Import" in globals():
    from SCons.Script import COMMAND_LINE_TARGETS

    if "nobuild" not in COMMAND_LINE_TARGETS:
        Import("env", "projenv")
        configure(env, projenv)
