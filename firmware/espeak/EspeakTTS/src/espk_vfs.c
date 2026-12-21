/* espk_vfs.c -- see espk_vfs.h.
 * SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE /* fmemopen on glibc */
#endif
#include "espk_vfs.h"

#include <ctype.h>
#include <errno.h>
#include <string.h>

static const char *g_path = "";
static size_t g_path_len = 0;
static const espk_vfs_file *g_files = NULL;
static int g_count = 0;

void espk_vfs_set(const char *path, const espk_vfs_file *files, int count) {
    g_path = path ? path : "";
    g_path_len = strlen(g_path);
    g_files = files;
    g_count = count;
}

/* path relative to the data directory, or NULL if outside it; "" = the directory */
static const char *relative(const char *path) {
    if (path == NULL || strncmp(path, g_path, g_path_len) != 0) return NULL;
    path += g_path_len;
    while (*path == '/' || *path == '\\') path++;
    return path;
}

/* case-insensitive: espeak lowercases voice names ("gmw/en-us" -> "lang/gmw/en-US") */
static int same(const char *a, const char *b, size_t n_b) {
    size_t i;
    for (i = 0; i < n_b; i++) {
        if (a[i] == 0) return 0;
        if (tolower((unsigned char)a[i]) != tolower((unsigned char)b[i])) return 0;
    }
    return 1;
}

static const espk_vfs_file *find(const char *rel) {
    size_t n = strlen(rel);
    int i;
    while (n > 0 && (rel[n - 1] == '/' || rel[n - 1] == '\\')) n--;
    for (i = 0; i < g_count; i++)
        if (strlen(g_files[i].name) == n && same(g_files[i].name, rel, n)) return &g_files[i];
    return NULL;
}

static int is_dir(const char *rel) {
    size_t n = strlen(rel);
    int i;
    while (n > 0 && (rel[n - 1] == '/' || rel[n - 1] == '\\')) n--;
    if (n == 0) return 1;
    for (i = 0; i < g_count; i++) {
        const char *f = g_files[i].name;
        if (strlen(f) > n && same(f, rel, n) && f[n] == '/') return 1;
    }
    return 0;
}

int espk_vfs_length(const char *path) {
    const char *rel = relative(path);
    const espk_vfs_file *f;
    if (rel == NULL) return -ENOENT;
    f = find(rel);
    if (f) return (int)f->size;
    return is_dir(rel) ? -EISDIR : -ENOENT;
}

const void *espk_vfs_data(const char *path, size_t *size) {
    const char *rel = relative(path);
    const espk_vfs_file *f = rel ? find(rel) : NULL;
    if (f == NULL) return NULL;
    if (size) *size = f->size;
    return f->data;
}

FILE *espk_vfs_fopen(const char *path, const char *mode) {
    const char *rel = relative(path);
    const espk_vfs_file *f = rel ? find(rel) : NULL;
    if (f == NULL || f->size == 0 || (mode && mode[0] != 'r')) {
        errno = ENOENT;
        return NULL;
    }
    return fmemopen((void *)f->data, f->size, "r");
}
