# Encoder interrupts

[ISRScheduler](../arduino/src/ISRScheduler.cpp) attaches external interrupts for M1 and M2. M3 and M4 use the pin-change groups on ports K and B. Moving either pair requires checking the interrupt mask and vector as well as [pins.h](../arduino/src/pins.h).

[EncoderCounter](../arduino/src/modules/EncoderCounter.cpp) handles 4× quadrature by comparing the previous and current A/B states. Invalid two-bit jumps add no counts. In 2× mode only A transitions contribute. The counter and last valid edge time are read together when calculating velocity.

`ENCODER_PPR` in [config.h](../arduino/src/config.h) is the **4× count per revolution**. With the default encoder, one revolution should give 1,440 counts in 4× mode or 720 in 2× mode. Use [test_encoder](../tests/test_encoder/test_encoder.ino) to turn one shaft by hand and verify count and sign before powering a closed loop. Motor output direction, encoder inversion and odometry direction are separate settings.
