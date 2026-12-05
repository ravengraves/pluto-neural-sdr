#ifndef KBNN_RADIO_QUALITY_H
#define KBNN_RADIO_QUALITY_H
#include <stdint.h>

/* Channel power can fall below 0.1 when fabric AGC is dominated by noise. */
static inline int kbnn_pilot_estimate_usable(double h,double sigma) {
    return h>=.0001 && h<=10 && sigma>0 && sigma<=4;
}

static inline int kbnn_squelch_base(int exponent,unsigned gain_steps,int fixed_gain_comp) {
    if (!fixed_gain_comp) return exponent;
    int base=exponent-(int)gain_steps;
    return base<1 ? 1 : base; /* zero disables squelch */
}

#endif
