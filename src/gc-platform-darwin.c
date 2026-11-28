#include <mach-o/dyld.h>
#include <mach-o/getsect.h>
#include <mach-o/loader.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <unistd.h>

#define GC_IMPL 1

#include "debug.h"
#include "gc-align.h"
#include "gc-assert.h"
#include "gc-platform.h"

#if !defined(__LP64__)
#error Only 64-bit Darwin is supported
#endif

uintptr_t gc_platform_current_thread_stack_base(void) {
  // On Darwin, pthread_get_stackaddr_np returns the cold end of the
  // stack (its highest address), for the main thread as well as for
  // threads made by pthread_create.
  return (uintptr_t)pthread_get_stackaddr_np(pthread_self());
}

// Global conservative roots
// =========================
//
// This follows the Darwin support in BDW-GC's dyn_load.c:
// https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1128-L1426
//
// As there, dyld tells us about each image (the main executable, and
// each dylib or bundle) as it is loaded and unloaded, and we scan a fixed
// list of named writable sections in each one.  Unlike BDW-GC, which
// adds the sections to its general table of static roots, we keep a
// list of each image's sections, and hold a lock while visiting them
// that prevents dyld from unmapping an image in the meantime.

// The writable sections that BDW-GC scans: GC_dyld_sections,
// https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1154-L1169
// These are all in the __DATA segment.  Notably, this excludes
// __DATA_CONST (pointers that become read-only after load),
// __DATA_DIRTY, and the dyld and Objective-C metadata sections.
static const char *const data_sections[] = {
  SECT_DATA,
  // Used by FSF GCC.
  "__static_data",
  SECT_BSS,
  SECT_COMMON,
  // FSF GCC: zero-sized objects, for targets supporting section anchors.
  "__zobj_data",
  "__zobj_bss",
};

// FSF GCC also makes aligned BSS sections on demand, with the log2 of
// the alignment as a suffix (e.g. "__bss3"): GC_dyld_bss_prefixes and
// L2_MAX_OFILE_ALIGNMENT,
// https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1171-L1187
static const char *const bss_section_prefixes[] = {
  "__bss", "__pu_bss", "__zo_bss", "__zo_pu_bss",
};
#define L2_MAX_OFILE_ALIGNMENT 15

#define COUNT_OF(x) (sizeof(x) / sizeof((x)[0]))
#define MAX_IMAGE_ROOTS \
  (COUNT_OF(data_sections) \
   + COUNT_OF(bss_section_prefixes) * (L2_MAX_OFILE_ALIGNMENT + 1))

struct image_roots {
  const struct mach_header *header;
  struct image_roots *next;
  size_t count;
  struct { uintptr_t start, end; } ranges[];
};

// Images with at least one root section, most recently loaded first.
static struct image_roots *images;
// Held while adding an image, removing one, or visiting their roots.
static pthread_mutex_t images_lock = PTHREAD_MUTEX_INITIALIZER;
static int callbacks_registered;

static void add_section(const struct mach_header *header, const char *name,
                        struct image_roots *roots) {
  // BDW-GC uses getsectiondata, which finds a section by name and returns
  // its address with the image's slide already applied, and skips
  // sections smaller than a pointer: dyld_section_add_del,
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1232-L1241
  unsigned long size = 0;
  uint8_t *data =
    getsectiondata((const struct mach_header_64*)header, SEG_DATA, name,
                   &size);
  if (!data || size < sizeof(void*))
    return;

  // GC_add_roots_inner then rounds the range inward to word boundaries:
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/mark_rts.c#L124-L129
  uintptr_t start = align_up((uintptr_t)data, sizeof(void*));
  uintptr_t end = align_down((uintptr_t)data + size, sizeof(void*));
  if (start >= end)
    return;

  GC_ASSERT(roots->count < MAX_IMAGE_ROOTS);
  roots->ranges[roots->count].start = start;
  roots->ranges[roots->count].end = end;
  roots->count++;
}

static void add_image(const struct mach_header *header, intptr_t slide) {
  // BDW-GC's add callback, GC_dyld_image_add, looks up each fixed section
  // and then each aligned BSS section, whose names it formats as
  // "%s%ld%s" with prefix, alignment and an empty suffix:
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1263-L1311
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/include/private/gc_priv.h#L4498-L4500
  //
  // BDW-GC also skips this when GC_no_dls is set (above), and lets the
  // user filter sections with GC_has_static_roots:
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1243-L1252
  // Whippet has neither.
  //
  // We compute the ranges once here, not on each collection, so that
  // collections need not call into dyld.  dyld may hold its own lock
  // while calling this, so it only parses the image's load commands,
  // which are already in memory, and briefly takes images_lock.
  GC_ASSERT_EQ(header->magic, MH_MAGIC_64);
  struct image_roots *roots =
    malloc(sizeof(*roots) + MAX_IMAGE_ROOTS * sizeof(roots->ranges[0]));
  if (!roots) {
    perror("failed to allocate image roots");
    GC_CRASH();
  }
  roots->header = header;
  roots->count = 0;

  for (size_t i = 0; i < COUNT_OF(data_sections); i++)
    add_section(header, data_sections[i], roots);
  for (size_t j = 0; j < COUNT_OF(bss_section_prefixes); j++) {
    for (long i = 0; i <= L2_MAX_OFILE_ALIGNMENT; i++) {
      // Mach-O section names are at most 16 bytes.
      char name[17];
      snprintf(name, sizeof(name), "%s%ld", bss_section_prefixes[j], i);
      add_section(header, name, roots);
    }
  }

  if (roots->count == 0) {
    // No root sections; nothing to track.
    free(roots);
    return;
  }

  pthread_mutex_lock(&images_lock);
  roots->next = images;
  images = roots;
  pthread_mutex_unlock(&images_lock);
}

static void remove_image(const struct mach_header *header, intptr_t slide) {
  // BDW-GC's remove callback, GC_dyld_image_remove, removes the image's
  // sections from its root table again:
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1253-L1255
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1313-L1317
  //
  // dyld calls this before it unmaps the image.  Taking images_lock
  // therefore makes dlclose wait until any visit in progress, which may
  // be reading this image's sections, has finished.
  struct image_roots *found = NULL;
  pthread_mutex_lock(&images_lock);
  for (struct image_roots **link = &images; *link; link = &(*link)->next) {
    if ((*link)->header == header) {
      found = *link;
      *link = found->next;
      break;
    }
  }
  pthread_mutex_unlock(&images_lock);
  free(found);
}

static void register_image_callbacks(void) {
  // BDW-GC registers its callbacks in GC_init_dyld, called from GC_init:
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1328-L1377
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/misc.c#L1600-L1606
  // As it notes, dyld calls the add callback right away for every image
  // already loaded, including the main executable, and later for each
  // new one; there is no separate registration of the main program's
  // data (GC_register_main_static_data):
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1418-L1423
  //
  // Also as it notes, dyld's functions take an internal lock, so they
  // must not be called while the world is stopped, as a stopped thread
  // could hold it; hence registering here, from gc_init.  For the same
  // reason, nothing here calls into dyld while visiting roots.
  //
  // Unlike BDW-GC, register the remove callback first.  Otherwise an
  // image unloaded between the two registrations would stay in our list.
  _dyld_register_func_for_remove_image(remove_image);
  _dyld_register_func_for_add_image(add_image);
  callbacks_registered = 1;

  // BDW-GC then forces all of the program's lazily bound symbols to be
  // bound, with dlopen(NULL, RTLD_NOW), unless DYLD_BIND_AT_LAUNCH is set:
  // https://github.com/bdwgc/bdwgc/blob/4caa187c7efc0ce4b1ee775c3c863157858e1da8/dyn_load.c#L1379-L1415
  // That is for the same reason: binding a lazy symbol stub for the
  // first time may need dyld's lock.  We don't do this.  BDW-GC stops
  // threads at arbitrary points, but Whippet only stops mutators at
  // safepoints, so the only thread that can hold dyld's lock while we
  // collect is one in dlclose, waiting in remove_image for us to finish
  // visiting roots.  As of macOS 27, a thread waiting in a remove-image
  // callback does not block lazy binding in other threads (only lookups
  // like _dyld_get_image_header); and binaries built for macOS 12 or
  // later use chained fixups, which bind every symbol at load time.
}

void gc_platform_init(void) {
  static pthread_once_t once = PTHREAD_ONCE_INIT;
  pthread_once(&once, register_image_callbacks);
}

void gc_platform_visit_global_conservative_roots(gc_global_root_visitor visit,
                                                 struct gc_heap *heap,
                                                 void *data) {
  if (!callbacks_registered) {
    fprintf(stderr, "gc_platform_init not called before visiting roots\n");
    GC_CRASH();
  }

  // Hold images_lock for the whole visit, so that no image in the list
  // can be unmapped while VISIT reads its sections (see remove_image).
  pthread_mutex_lock(&images_lock);
  for (struct image_roots *roots = images; roots; roots = roots->next) {
    for (size_t i = 0; i < roots->count; i++) {
      DEBUG("found roots for image %p: [%p,%p)\n", (void*)roots->header,
            (void*)roots->ranges[i].start, (void*)roots->ranges[i].end);
      visit(roots->ranges[i].start, roots->ranges[i].end, heap, data);
    }
  }
  pthread_mutex_unlock(&images_lock);
}

int gc_platform_processor_count(void) {
  // Darwin has no CPU affinity masks; just use the online CPU count.
  long count = sysconf(_SC_NPROCESSORS_ONLN);
  return count < 1 ? 1 : (int)count;
}

int gc_platform_discard_memory(void *ptr, size_t size) {
  GC_ASSERT_EQ((uintptr_t)ptr, align_down((uintptr_t)ptr, getpagesize()));
  GC_ASSERT_EQ(size, align_down(size, getpagesize()));
  // Callers rely on discarded memory reading back as zero, as it does
  // with MADV_DONTNEED on Linux.  On Darwin, neither MADV_DONTNEED nor
  // MADV_FREE guarantees that, so instead atomically replace the range
  // with a fresh anonymous mapping, which returns the old pages to the
  // system and leaves zero-fill-on-demand pages in their place.
  void *mem = mmap(ptr, size, PROT_READ|PROT_WRITE,
                   MAP_PRIVATE|MAP_ANON|MAP_FIXED, -1, 0);
  if (mem != MAP_FAILED)
    return 1;
  perror("failed to discard memory");
  return 0;
}
