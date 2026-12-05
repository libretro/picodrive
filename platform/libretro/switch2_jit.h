/* Switch 2 (libounce) JIT memory for the SH2 drc, see switch2_jit.c */
#ifndef SWITCH2_JIT_H
#define SWITCH2_JIT_H

#include <stddef.h>

/* the address of the rw view minus that of the rx view */
extern ptrdiff_t tcache_wdelta;

/* the rx view of size bytes (created on the first call), NULL without JIT */
void *switch2_jit_get(size_t size);
/* makes [start, end) of the rx view run what was written to the rw view */
void switch2_jit_publish(void *start, void *end);

#endif
