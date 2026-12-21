/* espk_vfs.h -- espeak-ng data files served from memory (flash), no file system.
 * SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef ESPK_VFS_H
#define ESPK_VFS_H

#include <stddef.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *name;   /* relative to the data directory, e.g. "lang/gmw/en-US" */
    const void *data;
    size_t size;
} espk_vfs_file;

/* The data directory is called PATH (any string; espeak builds paths from it). */
void espk_vfs_set(const char *path, const espk_vfs_file *files, int count);

/* size of a file, -EISDIR for a directory, -ENOENT if absent (GetFileLength) */
int espk_vfs_length(const char *path);
/* the bytes of a file in place, or NULL */
const void *espk_vfs_data(const char *path, size_t *size);
/* a read-only FILE over a file (fmemopen), or NULL */
FILE *espk_vfs_fopen(const char *path, const char *mode);

#ifdef __cplusplus
}
#endif

/* inside the patched espeak-ng sources only */
#ifdef ESPK_VFS_REDIRECT
#define fopen(p, m) espk_vfs_fopen((p), (m))
#endif

#endif
