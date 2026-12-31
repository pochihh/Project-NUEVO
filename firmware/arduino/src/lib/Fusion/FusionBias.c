#include "FusionBias.h"
#include <math.h>

#define CUTOFF_FREQUENCY (0.02f)

#define TIMEOUT (5)

#define THRESHOLD (3.0f)

void FusionBiasInitialise(FusionBias *const bias, const unsigned int sampleRate) {
    bias->filterCoefficient = 2.0f * (float) M_PI * CUTOFF_FREQUENCY * (1.0f / (float) sampleRate);
    bias->timeout = TIMEOUT * sampleRate;
    bias->timer = 0;
    bias->gyroscopeOffset = FUSION_VECTOR_ZERO;
}

FusionVector FusionBiasUpdate(FusionBias *const bias, FusionVector gyroscope) {

    gyroscope = FusionVectorSubtract(gyroscope, bias->gyroscopeOffset);

    if ((fabsf(gyroscope.axis.x) > THRESHOLD) || (fabsf(gyroscope.axis.y) > THRESHOLD) || (fabsf(gyroscope.axis.z) > THRESHOLD)) {
        bias->timer = 0;
        return gyroscope;
    }

    if (bias->timer < bias->timeout) {
        bias->timer++;
        return gyroscope;
    }

    bias->gyroscopeOffset = FusionVectorAdd(bias->gyroscopeOffset, FusionVectorScale(gyroscope, bias->filterCoefficient));
    return gyroscope;
}
