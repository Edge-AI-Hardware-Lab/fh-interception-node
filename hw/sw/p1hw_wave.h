/* p1hw_wave.h -- declaration of the hopping test waveform generator.
 * fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.
 */

#ifndef P1HW_WAVE_H
#define P1HW_WAVE_H
#include <stdint.h>
#include <stdio.h>

size_t p1_hop_wave(uint64_t *s, FILE *truth, int hops, size_t dwell, size_t on,
                   double fs, double span, double symrate, double amp, size_t ramp);
#endif
