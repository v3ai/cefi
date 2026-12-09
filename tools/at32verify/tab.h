#ifndef TAB_H
#define TAB_H
#include <stdint.h>
typedef struct { const char *n; uintptr_t a; } tab_ent;
extern const tab_ent art_tab[];
extern const tab_ent my_tab[];
extern const tab_ent art_bits[];
extern const tab_ent my_bits[];
#endif
