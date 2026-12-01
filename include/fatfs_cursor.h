#pragma once
#include "ff.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Same read/locking/LFN implementation as f_readdir; exports the entry's
 * cluster before advancing to the next physical directory offset. */
FRESULT f_readdir_cluster(FF_DIR *directory, FILINFO *entry, DWORD *cluster);
/* volume must name the FAT root (e.g. "0:/"). The namespace must be unchanged.
 * Validates . and .. or reopens path and checks its cluster before seeking.
 * parent=0 always uses path. UINT32_MAX means end of directory.
 * replaced distinguishes a changed path cluster from other invalid objects. */
FRESULT f_opendir_cursor(FF_DIR *directory, const TCHAR *volume, const TCHAR *path,
                         DWORD cluster, DWORD parent, DWORD offset, int *replaced);
#ifdef __cplusplus
}
#endif
