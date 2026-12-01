// #########################################################
// ################# Ring buffer ###########################
// #########################################################
#ifndef INC_RING_BUFFER_HPP
#define INC_RING_BUFFER_HPP

#ifdef __cplusplus

#include <array>

template<typename T, size_t N>
class RingBuffer
{
    public:
        RingBuffer():
            m_head(0),
            m_tail(0)
        {}


        ~RingBuffer() = default;


        bool write(T item)
        {
            size_t next_head = (m_head + 1) % m_buffer.size();
            if (next_head == m_tail)
            {
                return false; // buffer full. Note: deliberately wastes one slot in the buffer to avoid tracking a overflow condition
            }
            
            m_buffer[m_head] = item;

            __disable_irq();
            m_head = next_head;
            __enable_irq();

            return true;
        }


        size_t read_n(T* buffer, size_t n)
        {
            /* Retrieve up to 'n' items from the buffer. */
            size_t count = 0;

            __disable_irq();
            while (count < n && m_tail != m_head) {
                buffer[count++] = m_buffer[m_tail];
                m_tail = (m_tail + 1) % m_buffer.size();
            }
            __enable_irq();
            return count;
        }


        std::pair<std::array<T, N>, size_t> read_available()
        {
            /* Retrieve all available items from the buffer, rest is zero. */
            std::array<T, N> buffer = {0};
            size_t count = read_n(buffer.data(), available());
            return {buffer, count};
        }


        bool push(T item)
        {
            /* push is just an alias for write for when ring buffer is used as a queue. */
            return write(item);
        }

        // TODO: return item by value with std::optional to indicate empty buffer?
        bool pop(T& item)
        {
            /* retrieve just the latest element from the buffer (fifo principle) */
            return read_n(&item, 1) == 1;
        }

        // TODO: double check
        size_t available()
        {
            size_t n = 0;

            __disable_irq();
            if (m_head >= m_tail)
            {
                n = m_head - m_tail;
            }
            else
            {
                n = m_buffer.size() - (m_tail - m_head);
            }
            __enable_irq();

            return n;
        }


        bool empty() const
        {
            return m_tail == m_head;
        }


        bool full() const
        {
            return (m_head + 1) % m_buffer.size() == m_tail;
        }

        void clear()
        {
            __disable_irq();
            m_head = 0;
            m_tail = 0;
            __enable_irq();
        }


    private:
        std::array<T, N> m_buffer;
        volatile size_t m_head;
        volatile size_t m_tail;
};

#endif
#endif // INC_RING_BUFFER_HPP