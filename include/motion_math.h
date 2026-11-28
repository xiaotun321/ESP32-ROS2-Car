#pragma once
#include <math.h>
namespace motion {
inline void limitPair(float &left, float &right, float limit) {
    const float peak = fmaxf(fabsf(left), fabsf(right));
    if (peak > limit) { left *= limit / peak; right *= limit / peak; }
}
inline bool twistToRpm(double linear, double angular, float diameter,
                       float track, float maxRpm, float &left, float &right) {
    if (!isfinite(linear) || !isfinite(angular) || fabs(linear) > 10 || fabs(angular) > 20 ||
        !isfinite(diameter) || !isfinite(track) || !isfinite(maxRpm) ||
        diameter <= 0 || track <= 0 || maxRpm <= 0) return false;
    const double scale = 60.0 / (3.14159265358979323846 * diameter);
    left = (linear - angular * track * 0.5) * scale;
    right = (linear + angular * track * 0.5) * scale;
    if (!isfinite(left) || !isfinite(right)) return false;
    limitPair(left, right, maxRpm); // Preserve curvature when limiting wheel speeds.
    return true;
}
}
