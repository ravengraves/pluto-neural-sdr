#include "kbnn_radio_quality.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    /* Measured low-amplitude pilots with positive SNR: they pass the SNR
       prefilter and must not be rejected just because h2 is below 0.1. */
    assert(kbnn_pilot_estimate_usable(.0111459585,.0076974722));
    assert(kbnn_pilot_estimate_usable(.15,.055));
    assert(!kbnn_pilot_estimate_usable(-.01,.016));
    assert(!kbnn_pilot_estimate_usable(11,.016));
    assert(!kbnn_pilot_estimate_usable(.15,5));
    assert(!kbnn_pilot_estimate_usable(.15,0));
    assert(kbnn_squelch_base(17,20,1)==1);
    assert(kbnn_squelch_base(12,7,1)==5);
    assert(kbnn_squelch_base(17,0,1)==17);
    assert(kbnn_squelch_base(17,20,0)==17);
    puts("PASS radio quality: weak pilots and gain-referenced squelch");
    return 0;
}
