// Offline benchmark. No live MCU, printer objects or Klipper connection.
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include "list.h"
#include "stepcompress.h"

static struct list_head q;
static struct stepcompress *sc;

int generate(int micro, int dir) {
    list_init(&q);
    sc = stepcompress_alloc(&q);
    stepcompress_fill(sc, 0, 96, 1, 2);
    stepcompress_set_time(sc, 0., 48000000.);
    int n = 600 * micro;
    for (int j=0; j<n; j++) {
        double x = j * 0.2 / micro;
        double t = .010 + (x + .0013 * sin(31.4159265359*x)) / 160.;
        int direction = dir;
        if (dir == 2) {
            // Alternating ramps with pauses and three reversals.
            int leg = j / (150 * micro);
            double u = (j % (150 * micro)) / (150. * micro);
            direction = leg & 1;
            t = .010 + .25 * leg + .2 * (u + .08 * sin(6.28318530718*u));
        }
        if (stepcompress_append(sc, direction, 0., t)) return -1;
    }
    stepcompress_commit(sc);
    return stepcompress_flush(sc, 1000000000ULL);
}
int64_t reference(uint64_t t) { return stepcompress_find_past_position(sc,t); }
int pull(struct pull_history_steps *p, int max) {
    return stepcompress_extract_old(sc,p,max,0,1000000000ULL);
}
// Input times ascending, standard last-edge histories only.
int sweep(struct pull_history_steps *p, int cap, uint64_t *t, int64_t *out, int n) {
    int k = pull(p,cap);
    if (!k || k==cap) return -1;
    int j = k-1;
    for (int i=0; i<n; i++) {
        if (i && t[i]<t[i-1]) return -2;
        while (j>0 && t[i]>=p[j-1].first_clock) --j;
        const struct pull_history_steps *r = p+j;
        int dir = r->step_count<0 ? -1 : 1;
        int lo=0, hi=abs(r->step_count);
        if (t[i]>=r->last_clock) lo=hi;
        while (lo<hi) {
            int64_t m=(lo+hi+1)/2;
            uint64_t edge=r->first_clock+(m-1)*r->interval
                + (m-1)*m*r->add/2;
            if (edge<=t[i]) lo=m;
            else hi=m-1;
        }
        out[i]=r->start_position+dir*lo;
    }
    return 0;
}

#include <stddef.h>
#define FIELD(member) offsetof(struct pull_history_steps, member)
int describe(int *layout) {
    layout[0]=FIELD(first_clock); layout[1]=FIELD(last_clock);
    layout[2]=FIELD(start_position); layout[3]=FIELD(interval);
    layout[4]=FIELD(step_count); layout[5]=FIELD(add);
    layout[6]=sizeof(((struct pull_history_steps *)0)->interval);
    return sizeof(struct pull_history_steps);
}
