#pragma once
#include "ff.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Same read/locking/LFN implementation as f_readdir; exports the entry's
 * cluster before advancing to the next physical directory offset. */
FRESULT f_readdir_cluster(FF_DIR *directory, FILINFO *entry, DWORD *cluster);
/* volume must name the FAT root (e.g. "0:/"). The namespace must be unchanged.
 * Validates . and .. before seeking; UINT32_MAX means end of directory. */
FRESULT f_opendir_cursor(FF_DIR *directory, const TCHAR *volume,
                         DWORD cluster, DWORD parent, DWORD offset);
#ifdef __cplusplus
}
#endif
