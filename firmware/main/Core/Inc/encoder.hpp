// #########################################################
// ################# Quadrature encoder ####################
// #########################################################
#ifndef ENCODER_HPP
#define ENCODER_HPP

#ifdef __cplusplus

#include "hw.hpp"

struct EncoderConfig
{
    TIM_TypeDef* instance;    // TIM1-5 or TIM8, used as a 16-bit counter
    GpioPin a;                // -> CH1
    GpioPin b;                // -> CH2
    GpioPin index;            // -> CH3 input capture; port = nullptr if not connected
    uint32_t counts_per_rev;  // PPR x 4
    bool invert;              // flip the counting direction
    uint8_t filter;           // input filter ICxF: 0 (off) .. 15
};

/*
    Quadrature encoder on a timer in encoder mode 3 (counts every edge of A and B, x4).

    The hardware counter is used as 16 bit on every timer. update() extends it to a
    32-bit position in software and must therefore run often enough that fewer than
    32768 counts pass between two calls. The index pulse is latched by the hardware
    (CNT -> CCR3) and picked up by the next update().

    The velocity is the count difference over the update period, so its resolution is
    2*pi / (counts_per_rev * dt): coarse at short periods and low speeds.
*/
class Encoder
{
    public:
        explicit Encoder(const EncoderConfig& config);
        void initialize();
        void update(float dt_s);  // call periodically with the time since the last call

        int32_t counts() const { return m_counts; }
        float angle_rad() const;  // unbounded position, multiple turns accumulate
        float velocity_rad_s() const { return m_velocity; }
        bool index_seen() const { return m_index_seen; }
        int32_t index_counts() const { return m_index_counts; }  // position at the last index pulse

    private:
        const EncoderConfig m_config;
        uint16_t m_last_cnt = 0;
        int32_t m_counts = 0;
        float m_velocity = 0.0f;
        bool m_index_seen = false;
        int32_t m_index_counts = 0;

        bool has_index() const { return m_config.index.port != nullptr; }
};

#endif
#endif // ENCODER_HPP
