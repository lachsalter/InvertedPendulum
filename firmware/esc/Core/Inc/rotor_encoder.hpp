// #########################################################
// ################# Rotor encoder (FOC) ###################
// #########################################################
#ifndef ROTOR_ENCODER_HPP
#define ROTOR_ENCODER_HPP

#ifdef __cplusplus

#include "hw.hpp"

struct RotorEncoderConfig
{
    TIM_TypeDef* instance;    // timer with encoder interface on CH1/CH2
    GpioPin a;                // -> CH1
    GpioPin b;                // -> CH2
    GpioPin index;            // -> CH3 input capture; port = nullptr if not connected
    uint32_t counts_per_rev;  // PPR x 4, at most 65536
    uint8_t filter;           // input filter ICxF: 0 (off) .. 15
};

/*
    Quadrature encoder on a timer in encoder mode 3 (x4), for the FOC loop.

    Unlike the main firmware's Encoder, the counter wraps at exactly one revolution
    (ARR = counts_per_rev - 1), so CNT is the mechanical angle within the revolution.
    The FOC interrupt reads it through raw_count() without any software state, for any
    PPR. update() runs in the main loop only and accumulates the unwrapped position and
    the speed.
*/
class RotorEncoder
{
    public:
        explicit RotorEncoder(const RotorEncoderConfig& config);
        void initialize();

        // ISR-safe: position within the revolution, 0 .. counts_per_rev - 1
        uint32_t raw_count() const { return m_config.instance->CNT; }
        uint32_t counts_per_rev() const { return m_config.counts_per_rev; }

        // Main loop only
        void update(float dt_s);
        int32_t counts() const { return m_counts; }          // unwrapped, since power-up
        float velocity_rad_s() const { return m_velocity; }
        bool index_seen() const { return m_index_seen; }
        uint32_t index_raw_count() const { return m_index_raw; }  // CNT at the last index pulse

        // Signed difference b - a within one revolution (shortest way round)
        int32_t wrap_diff(uint32_t a, uint32_t b) const;

    private:
        const RotorEncoderConfig m_config;
        uint32_t m_last_raw = 0;
        int32_t m_counts = 0;
        float m_velocity = 0.0f;
        bool m_index_seen = false;
        uint32_t m_index_raw = 0;

        bool has_index() const { return m_config.index.port != nullptr; }
};

#endif
#endif // ROTOR_ENCODER_HPP
