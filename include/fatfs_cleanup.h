#pragma once
#include "ff.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The owner supplies identities read while verifying the imported source.
 * Storage ownership and a files/mount revision bind the plan until completion.
 * No pathname table or allocation is needed. Do not resume a failed plan. */
#define FF_DELETE_BATCH_MAX 16

typedef struct {
    LBA_t sector;
    DWORD cluster, bytes;
    WORD slot;
    /* Filled by the single directory traversal. */
    DWORD position, lfn;
    UINT references;
    BYTE seen;
} FF_DELETE_ITEM;

typedef struct {
    FF_DELETE_ITEM files[FF_DELETE_BATCH_MAX];
    DWORD parent, position, parents[17];
    UINT peer_count, scanning;
    FATFS *filesystem;
    WORD volume;
    UINT count, removed, visited;
    BYTE phase; /* 0=new, 1=scanning, 2=deleting, 3=done, 4=failed */
} FF_DELETE_BATCH;

/* Scan at most 64 entries, or remove one verified entry, per call.
 * Source identities must all refer to files in directory. peers lists other
 * known protocol directories (for example the root upload temporaries).
 * Paths must be fully qualified on the same FAT volume.
 * Each distinct directory is scanned once per batch. Never recurse.
 * On any failure discard the plan and verify sources again before retry. */
FRESULT f_delete_batch_step(const TCHAR *directory, const TCHAR *const *peers,
                            UINT peer_count, FF_DELETE_BATCH *batch);

#ifdef __cplusplus
}
#endif
