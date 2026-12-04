#include "imu_theta.hpp"

#include <cmath>

namespace
{
constexpr float PI = 3.14159265f;
constexpr float TWO_PI = 6.28318531f;
constexpr float MIN_DT = 0.001f;      // guards against equal stamps

float wrap(float a)
{
    a = std::fmod(a + PI, TWO_PI);
    if (a < 0.0f)
    {
        a += TWO_PI;
    }
    return a - PI;
}

float dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
}  // namespace


ImuTheta::ImuTheta(const ImuThetaConfig& config):
    m_config(config),
    m_k_p(1.0f / config.tau_s),
    m_k_i(0.25f / (config.tau_s * config.tau_s)),
    m_cos_delta(std::cos(config.delta)),
    m_sin_delta(std::sin(config.delta))
{
}


float ImuTheta::accel_angle(const float f[3]) const
{
    // Accelerometer in the arm frame
    const float fu = dot(f, m_config.u) - m_config.b_u;
    const float fv = dot(f, m_config.v) - m_config.b_v;
    const float f_r = (m_cos_delta * fu + m_sin_delta * fv) / m_config.k;
    const float f_t = (-m_sin_delta * fu + m_cos_delta * fv) / m_config.k;

    // Remove the tangential and centripetal acceleration of the tip: gravity is left
    const float w2 = m_rate * m_rate;
    const float g_cos = f_r + w2 * m_config.p_r + m_accel * m_config.p_t;
    const float g_sin = m_accel * m_config.p_r - w2 * m_config.p_t - f_t;
    return std::atan2(g_sin, g_cos);
}


void ImuTheta::update(uint32_t t_us, const float f[3], const float omega[3], bool saturated)
{
    m_rate = dot(omega, m_config.n) - m_config.b_g;

    const uint32_t gap_us = t_us - m_last_us;
    if (!m_started || gap_us > m_config.max_gap_us)
    {
        // Start: theta_ddot unknown (0), the angle from the accelerometer alone
        m_started = true;
        m_last_us = t_us;
        m_last_rate = m_rate;
        m_accel = 0.0f;
        m_bias = 0.0f;
        m_theta_acc = accel_angle(f);
        m_theta = m_theta_acc;
        return;
    }

    float dt = static_cast<float>(gap_us) * 1e-6f;
    if (dt <= 0.0f)
    {
        dt = MIN_DT;
    }
    m_last_us = t_us;

    // theta_ddot: rate difference through a first-order low-pass
    const float raw_accel = (m_rate - m_last_rate) / dt;
    const float alpha = dt / (dt + 1.0f / (TWO_PI * m_config.accel_lpf_hz));
    m_accel += alpha * (raw_accel - m_accel);

    m_theta_acc = accel_angle(f);

    float e = 0.0f;
    if (!saturated)
    {
        e = wrap(m_theta_acc - m_theta);
        m_bias -= m_k_i * e * dt;
    }
    m_theta = wrap(m_theta + (0.5f * (m_rate + m_last_rate) - m_bias + m_k_p * e) * dt);
    m_last_rate = m_rate;
}
