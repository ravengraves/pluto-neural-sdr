import json
import math
from pathlib import Path

import numpy as np

FEATURE_NAMES = ['log2_noise_plus1','log2_signal_plus1','log2_sigma2_plus1','log2_nominal_wscale_plus1','mod0','mod1','mod2']
LOG_MIN, LOG_MAX = -math.log(8.), math.log(4.)


def make_features(noise, signal, sigma2, nominal_wscale, mod):
    return np.array([math.log2(1+max(0,float(noise))),math.log2(1+max(0,float(signal))),
                     math.log2(1+max(0,int(sigma2))),math.log2(1+(int(nominal_wscale)&65535)),
                     *[float(int(mod)==i) for i in range(3)]],dtype=np.float64)


