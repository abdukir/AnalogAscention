// SPDX-License-Identifier: GPL-3.0-or-later
// the decoders' scratch arrays, one block for each thread that decodes. They used to be thread-local arrays: every
// thread of the program then carried all of them (0.9 MB, cleared by the C library as it starts), the HUD's, the web page's
// and the log's too - 24 MB with 26 threads, on a receiver with 148 (measured on the P1's system in an emulator).
//
// AA_WORK(name, type) makes, for this file:
//   name_p          this thread's block, NULL until it has one
//   name_get()      this thread gets its block (zeros) if it has none: from those put by, else a new one. It is given back
//                   when the thread ends. Without memory the program ends with a word, as it would at a stack's page.
//   name_reserve(n) n more blocks are put by for threads about to be started; -1: no memory, and none is started.
#ifndef AA_WORK_H
#define AA_WORK_H
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#define AA_WORK_MAX 8
#define AA_WORK(name, type) \
    static __thread type *name##_p; \
    static pthread_mutex_t name##_mu = PTHREAD_MUTEX_INITIALIZER; static type *name##_by[AA_WORK_MAX]; static int name##_n; \
    static pthread_key_t name##_key; static pthread_once_t name##_once = PTHREAD_ONCE_INIT; \
    static void name##_end(void *p) { name##_p = NULL; munmap(p, sizeof(type)); } \
    static void name##_init(void) { if (pthread_key_create(&name##_key, name##_end)) abort(); } \
    static type *name##_map(void) { void *p = mmap(NULL, sizeof(type), PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0); return p == MAP_FAILED ? NULL : (type *)p; } \
    static __attribute__((unused)) int name##_reserve(int n) { \
        int r = 0; pthread_mutex_lock(&name##_mu); \
        for (n += name##_n; name##_n < n && name##_n < AA_WORK_MAX;) { type *p = name##_map(); if (!p) { r = -1; break; } name##_by[name##_n++] = p; } \
        pthread_mutex_unlock(&name##_mu); return r; } \
    static __attribute__((noinline, cold)) type *name##_new(void) { \
        pthread_once(&name##_once, name##_init); pthread_mutex_lock(&name##_mu); \
        type *p = name##_n ? name##_by[--name##_n] : NULL; pthread_mutex_unlock(&name##_mu); \
        if (!p && !(p = name##_map())) { fprintf(stderr, "aa: decoder: no memory for a thread's work arrays\n"); abort(); } \
        pthread_setspecific(name##_key, p); return name##_p = p; } \
    static inline __attribute__((unused)) type *name##_get(void) { type *p = name##_p; return __builtin_expect(p != NULL, 1) ? p : name##_new(); }
#endif
