// Stub for tests/test_phase_sk.py: phase_sk.c built without Klipper
#include <stddef.h>
#if defined(__GNUC__) && !defined(__clang__)
#define __visible __attribute__((externally_visible))
#else
#define __visible __attribute__((visibility("default")))
#endif
#define container_of(ptr, type, member) \
    ((type *)((char *)(ptr) - offsetof(type, member)))
