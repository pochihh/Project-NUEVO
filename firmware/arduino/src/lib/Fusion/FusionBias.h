#ifndef FUSION_BIAS_H
#define FUSION_BIAS_H

#include "FusionMath.h"

typedef struct {
    float filterCoefficient;
    unsigned int timeout;
    unsigned int timer;
    FusionVector gyroscopeOffset;
} FusionBias;

void FusionBiasInitialise(FusionBias *const bias, const unsigned int sampleRate);

FusionVector FusionBiasUpdate(FusionBias *const bias, FusionVector gyroscope);

#endif
