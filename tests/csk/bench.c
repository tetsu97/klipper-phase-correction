// Fixed CPU-only workload for tools/bench_phase_sk.py.
#include "../../phase_correction/phase_sk.c"

static double
linear_pos(struct stepper_kinematics *sk, struct move *m, double t)
{
    return m->start_pos.x + m->start_v * t;
}

static struct phase_sk ps;
static struct stepper_kinematics inner = { .calc_position_cb = linear_pos };

#if defined(__GNUC__) && !defined(__clang__)
#define ENTRY __attribute__((externally_visible))
#else
#define ENTRY __visible
#endif

int ENTRY
fixture(int nh, int len)
{
    ps_lut_init();
    ps.inner = &inner;
    phase_sk_set_params(&ps.sk, 0., .2, 7.853981633974483, .5, 5., 290., 310., 10.);
    int hs[] = {1, 2, 4, 8, 3, 5, 6, 7};
    phase_sk_set_harmonics(&ps.sk, nh, hs);
    for (int d = 0; d < 2; d++) {
        for (int i = 0; i < nh; i++) {
            double v[PS_NSPD], mag[PS_NSPD], pha[PS_NSPD];
            int n = nh == 3 ? len : len - (i * 3 + d) % len;
            for (int j = 0; j < n; j++) {
                v[j] = 10. + 270. * j / (len - 1) + (nh == 3 ? 0. : i * .1);
                mag[j] = .001 * (i + 1) / (j + 1);
                pha[j] = .2 * i + .15 * j + .3 * d;
            }
            phase_sk_set_table(&ps.sk, d, i, n, v, mag, pha);
        }
    }
    return PS_ARM_FAST;
}

void ENTRY
positions(int n, const double *x, const double *v, double *out)
{
    struct move m = { .move_t = .1 };
    for (int i = 0; i < n; i++) {
        m.start_pos.x = x[i];
        m.start_v = v[i];
        out[i] = ps_calc_position(&ps.sk, &m, .01);
    }
}
