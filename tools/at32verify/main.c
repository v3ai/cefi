#include <stdio.h>
#include <string.h>
#include "tab.h"

static int cmp(const char *what, const tab_ent *mine, const tab_ent *art)
{
    int bad = 0, n = 0;
    const tab_ent *a, *m;

    for (m = mine; m->n; m++) {
        int found = 0;
        for (a = art; a->n; a++)
            if (strcmp(a->n, m->n) == 0) {
                found = 1;
                n++;
                if (a->a != m->a) {
                    printf("MISMATCH %s: cefi 0x%lx, Artery 0x%lx\n", m->n,
                           (unsigned long)m->a, (unsigned long)a->a);
                    bad++;
                }
            }
        if (!found) {
            printf("NOT IN ARTERY TABLE %s\n", m->n);
            bad++;
        }
    }
    printf("%s: checked %d, %d problems\n", what, n, bad);
    return bad;
}

int main(void)
{
    int bad = cmp("register addresses", my_tab, art_tab);
    bad += cmp("bit positions", my_bits, art_bits);
    return bad != 0;
}
