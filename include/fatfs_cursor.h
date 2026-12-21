#pragma once
#include "ff.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Same read/locking/LFN implementation as f_readdir; exports the entry's
 * cluster before advancing to the next physical directory offset. */
FRESULT f_readdir_cluster(FF_DIR *directory, FILINFO *entry, DWORD *cluster);
/* Read-only. A zero parent resolves path and returns its containing cluster.
 * A subsequent read may use leaf only while that same directory is unchanged. */
FRESULT f_open_sibling(FIL *file, const TCHAR *path, const TCHAR *leaf, DWORD *parent);
/* The caller verifies the file and chain are unchanged across close/open.
 * cluster contains byte offset - 1. Ineligible positions use ordinary seek. */
FRESULT f_lseek_cursor(FIL *file, FSIZE_t offset, DWORD first, DWORD cluster);
/* volume must name the FAT root (e.g. "0:/"). The namespace must be unchanged.
 * Validates . and .. or reopens path and checks its cluster before seeking.
 * parent=0 always uses path. UINT32_MAX means end of directory.
 * replaced distinguishes a changed path cluster from other invalid objects. */
FRESULT f_opendir_cursor(FF_DIR *directory, const TCHAR *volume, const TCHAR *path,
                         DWORD cluster, DWORD parent, DWORD offset, int *replaced);
#ifdef __cplusplus
}
#endif
