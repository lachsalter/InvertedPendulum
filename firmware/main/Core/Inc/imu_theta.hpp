// #########################################################
// ################# Pendulum angle from the IMU ###########
// #########################################################
#ifndef IMU_THETA_HPP
#define IMU_THETA_HPP

#ifdef __cplusplus

#include <cstdint>

/*
    Calibration and filter settings. The calibration comes from
    host/scripts/imu_theta.py, which fits it against the encoder and prints this block
    (--cpp); it holds as long as the IMU stays mounted the same way.
*/
struct ImuThetaConfig
{
    // Calibration (sensor coordinates, SI units)
    float n[3];             // pivot axis, scaled: theta_dot = n . omega - b_g
    float b_g;              // gyro bias about the pivot axis, rad/s
    float u[3];             // in-plane sensor directions, u x v = n
    float v[3];
    float delta;            // mounting angle of (u, v) against the arm frame, rad
    float k;                // accelerometer scale
    float p_r;              // sensor position from the pivot: along the arm, m
    float p_t;              //   and across it (direction of increasing theta), m
    float b_u;              // accelerometer offsets in (u, v), m/s^2
    float b_v;
    // Filter
    float tau_s;            // complementary filter time constant: k_P = 1/tau, k_I = k_P^2/4
    float accel_lpf_hz;     // low-pass of the theta_ddot estimate (rate difference)
    uint32_t max_gap_us;    // a longer gap between samples (IMU re-initialized) restarts the filter
};

/*
    Pendulum angle theta (0 upright, positive in the encoder's counting direction) from
    the BMX160 at the pendulum tip, the same estimator as host/scripts/imu_theta.py
    (method: imu_theta.md):

    - gyro: theta_dot = n . omega - b_g
    - accelerometer, compensated for the motion of the tip about the fixed pivot:
          (f_r, f_t) = R(-delta) ((f.u, f.v) - (b_u, b_v)) / k
          theta_acc  = atan2(theta_ddot p_r - theta_dot^2 p_t - f_t,
                             f_r + theta_dot^2 p_r + theta_ddot p_t)
      with theta_ddot from the low-passed difference of theta_dot
    - complementary filter with bias estimate (trapezoid integration):
          e = wrap(theta_acc - theta_hat)
          b_hat -= k_I e dt,   theta_hat += (theta_dot_avg - b_hat + k_P e) dt

    Runs once per IMU sample (100 Hz). The first sample, and the first after a gap,
    start theta_hat at theta_acc. Saturated samples do not correct the angle.
*/
class ImuTheta
{
    public:
        explicit ImuTheta(const ImuThetaConfig& config);

        // f in m/s^2, omega in rad/s (sensor axes), t_us: sample time stamp
        void update(uint32_t t_us, const float f[3], const float omega[3], bool saturated);
        void reset() { m_started = false; }

        bool valid() const { return m_started; }
        float theta() const { return m_theta; }          // fused, wrapped to +-pi, rad
        float theta_dot() const { return m_rate; }       // gyro, bias-corrected (calibration), rad/s
        float theta_acc() const { return m_theta_acc; }  // compensated accelerometer angle, rad
        float bias() const { return m_bias; }            // remaining gyro bias estimated by the filter, rad/s

    private:
        const ImuThetaConfig m_config;
        const float m_k_p;
        const float m_k_i;
        const float m_cos_delta;
        const float m_sin_delta;

        bool m_started = false;
        uint32_t m_last_us = 0;
        float m_rate = 0.0f;
        float m_last_rate = 0.0f;
        float m_accel = 0.0f;       // theta_ddot estimate, rad/s^2
        float m_theta_acc = 0.0f;
        float m_theta = 0.0f;
        float m_bias = 0.0f;

        float accel_angle(const float f[3]) const;
};

#endif
#endif // IMU_THETA_HPP
