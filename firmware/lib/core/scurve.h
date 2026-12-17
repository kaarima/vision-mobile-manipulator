// Cosine S-curve between two angles:
//   theta(t) = start + (end - start) * (1 - cos(pi * t / T)) / 2
// Speed is zero at both ends, so the arm starts and stops without a jolt.
// Peak speed is (pi / 2) * |end - start| / T, reached half way.
#pragma once
#include <math.h>
#include <stdint.h>

inline float sCurve(float start, float end, uint32_t elapsedMs, uint32_t durationMs) {
    if (durationMs == 0 || elapsedMs >= durationMs) return end;
    const float phase = float(M_PI) * float(elapsedMs) / float(durationMs);
    return start + (end - start) * 0.5f * (1.0f - cosf(phase));
}
