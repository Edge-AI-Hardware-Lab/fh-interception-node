/* p1hw_wave.c -- hopping 2-FSK test waveform generator for the transmitter.
 * fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.
 */

#define _GNU_SOURCE
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include "p1hw_wave.h"

size_t p1_hop_wave(uint64_t *s, FILE *truth, int hops, size_t dwell, size_t on,
                   double fs, double span, double symrate, double amp, size_t ramp)
{
    int grid = (int)floor(span / 2e6) + 1, k;
    uint32_t lcg = 0x1234567u;
    double ph = 0, dev = symrate / 4.0;
    size_t total = (size_t)hops * dwell, i;

    if (truth) fprintf(truth, "hop,start_sample,end_sample,fc_hz,cycle_samples,fs_hz\n");
    for (k = 0; k < hops; k++) {
        double fc;
        lcg = lcg * 1664525u + 1013904223u;
        fc = -span / 2 + 2e6 * (double)((lcg >> 8) % (uint32_t)grid);
        if (truth) fprintf(truth, "%d,%zu,%zu,%.0f,%zu,%.0f\n", k, (size_t)k * dwell,
                           (size_t)k * dwell + on, fc, total, fs);
        for (i = 0; i < dwell; i++) {
            int16_t iv = 0, qv = 0;
            if (i < on) {
                size_t sym = (size_t)((double)i * symrate / fs);
                uint32_t b = ((uint32_t)(sym * 2654435761u) >> 13 ^ (uint32_t)k * 40503u) & 1u;
                ph += 2 * M_PI * (fc + (b ? dev : -dev)) / fs;
                if (ph > M_PI) ph -= 2 * M_PI; else if (ph < -M_PI) ph += 2 * M_PI;
                double g = amp;
                if (ramp && i < ramp) g *= 0.5 * (1 - cos(M_PI * (i + 0.5) / ramp));
                else if (ramp && on - i <= ramp) g *= 0.5 * (1 - cos(M_PI * (on - i - 0.5) / ramp));
                iv = (int16_t)(lrint(g * 2047 * cos(ph)) * 16);
                qv = (int16_t)(lrint(g * 2047 * sin(ph)) * 16);
            }
            s[(size_t)k * dwell + i] = (uint64_t)(uint16_t)iv | ((uint64_t)(uint16_t)qv << 16);
        }
    }
    return total;
}
