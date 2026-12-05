/*
 * Switch 2 (libounce): the SH2 drc's translation cache in the process's JIT
 * memory. Code runs at the address switch2_jit_get returns (the Jit's rx
 * view) and the emitters write it tcache_wdelta bytes away (its rw view);
 * switch2_jit_publish makes a written range runnable. Kept apart from
 * libretro.c, whose types clash with <switch.h>.
 *
 * This work is licensed under the terms of MAME license.
 * See COPYING file in the top-level directory.
 */
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <switch.h>
#include <kaihen.h>

#include "switch2_jit.h"

ptrdiff_t tcache_wdelta;

static Jit jit;
static int jit_state; /* 0 not tried, 1 usable, -1 not available */

void *switch2_jit_get(size_t size)
{
   Result rc;

   if (jit_state == 0) {
      jit_state = -1;
      rc = jitCreate(&jit, size);
      if (R_FAILED(rc))
         printf("[JIT] jitCreate failed: %08X\n", (unsigned)rc);
      /* blocks are written and patched while others run, which the kind
       * of JIT that unmaps the code while it is written does not allow */
      else if (jit.type != JitType_CodeMemory && jit.rw_addr == jit.src_addr) {
         printf("[JIT] no separate writable view of the code\n");
         jitClose(&jit);
      } else {
         tcache_wdelta = (uint8_t *)jit.rw_addr - (uint8_t *)jit.rx_addr;
         jit_state = 1;
      }
   }
   return jit_state > 0 ? jit.rx_addr : NULL;
}

void switch2_jit_publish(void *start, void *end)
{
   size_t size = (uint8_t *)end - (uint8_t *)start;
   size_t offset = (uint8_t *)start - (uint8_t *)jit.rx_addr;
   void *written = (uint8_t *)jit.rw_addr + offset;

   if (!size)
      return;
   if (jit.type == JitType_CodeMemory)
      armDCacheFlush(written, size);
   else {
      Result rc = kaihenPublishJitAlias(&jit, offset, written, size);
      if (R_FAILED(rc)) {
         /* what would run next is not the code that was translated */
         printf("[JIT] publishing code failed: %08X\n", (unsigned)rc);
         abort();
      }
   }
   armICacheInvalidate(start, size);
}
