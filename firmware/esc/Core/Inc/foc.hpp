// #########################################################
// ################# FOC math ##############################
// #########################################################
#ifndef FOC_HPP
#define FOC_HPP

#ifdef __cplusplus

#include <cmath>

namespace foc
{

constexpr float TWO_PI = 6.283185307f;
constexpr float SQRT3_2 = 0.8660254038f;
constexpr float INV_SQRT3 = 0.5773502692f;

struct Duty
{
    float a, b, c;
};

inline float wrap_2pi(float x)
{
    x = std::fmod(x, TWO_PI);
    return x < 0.0f ? x + TWO_PI : x;
}

/*
    Voltage vector (u_d, u_q) in the rotor frame at electrical angle theta_e
    -> three duty cycles for centre-aligned PWM, space-vector style.

    1. Inverse Park: rotate (u_d, u_q) by theta_e into the stator frame (u_alpha, u_beta).
    2. Inverse Clarke: phase voltages u_a, u_b, u_c (sum 0).
    3. Shift all three by the same offset so that max and min are centred around
       vbus/2 (min-max injection, equivalent to SVPWM): usable vector length vbus/sqrt(3)
       instead of vbus/2 with plain sine PWM.
    The vector is limited to vbus/sqrt(3).
*/
inline Duty voltage_to_duty(float u_d, float u_q, float theta_e, float vbus)
{
    if (vbus <= 0.0f)
    {
        return {0.5f, 0.5f, 0.5f};
    }

    const float u_max = vbus * INV_SQRT3;
    const float mag = std::sqrt(u_d * u_d + u_q * u_q);
    if (mag > u_max)
    {
        const float s = u_max / mag;
        u_d *= s;
        u_q *= s;
    }

    const float c = std::cos(theta_e);
    const float s = std::sin(theta_e);
    const float u_alpha = u_d * c - u_q * s;
    const float u_beta  = u_d * s + u_q * c;

    const float u_a = u_alpha;
    const float u_b = -0.5f * u_alpha + SQRT3_2 * u_beta;
    const float u_c = -0.5f * u_alpha - SQRT3_2 * u_beta;

    const float u_hi = std::fmax(u_a, std::fmax(u_b, u_c));
    const float u_lo = std::fmin(u_a, std::fmin(u_b, u_c));
    const float offset = -0.5f * (u_hi + u_lo);

    return {0.5f + (u_a + offset) / vbus,
            0.5f + (u_b + offset) / vbus,
            0.5f + (u_c + offset) / vbus};
}

}  // namespace foc

#endif
#endif // FOC_HPP
