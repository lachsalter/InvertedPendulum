// #########################################################
// ################# Ring buffer ###########################
// #########################################################
#ifndef INC_RING_BUFFER_HPP
#define INC_RING_BUFFER_HPP

#ifdef __cplusplus

#include <array>
#include <atomic>
#include <cstddef>
#include <utility>

/*
    Ring buffer for exactly one producer and one consumer, e.g. a UART interrupt filling
    it and the main loop emptying it (or the other way round for TX).

    Lock-free: only the producer writes m_head, only the consumer writes m_tail. The
    release store of an index publishes the data written before it, the acquire load on
    the other side makes that data visible. No interrupt locking: ring_box's version
    disabled interrupts for the whole copy in read_n(), which at 1 Mbaud (a byte every
    10 us) blocked the receive interrupt long enough to lose bytes.

    Not safe for two producers or two consumers. One slot stays free to tell full from
    empty, so N - 1 items fit.
*/
template<typename T, size_t N>
class RingBuffer
{
    static_assert(N >= 2, "RingBuffer needs at least two slots");

    public:
        RingBuffer():
            m_head(0),
            m_tail(0)
        {}


        ~RingBuffer() = default;


        // Producer side
        bool write(T item)
        {
            const size_t head = m_head.load(std::memory_order_relaxed);
            const size_t next_head = (head + 1) % N;
            if (next_head == m_tail.load(std::memory_order_acquire))
            {
                return false; // buffer full. Note: deliberately wastes one slot in the buffer to avoid tracking a overflow condition
            }

            m_buffer[head] = item;
            m_head.store(next_head, std::memory_order_release);  // publish the item
            return true;
        }


        // Consumer side
        size_t read_n(T* buffer, size_t n)
        {
            /* Retrieve up to 'n' items from the buffer. */
            size_t tail = m_tail.load(std::memory_order_relaxed);
            const size_t head = m_head.load(std::memory_order_acquire);
            size_t count = 0;

            while (count < n && tail != head)
            {
                buffer[count++] = m_buffer[tail];
                tail = (tail + 1) % N;
            }
            m_tail.store(tail, std::memory_order_release);  // free the slots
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

        // Number of stored items; exact for the consumer, a lower bound of the free
        // space for the producer (the consumer may free slots concurrently)
        size_t available() const
        {
            const size_t head = m_head.load(std::memory_order_acquire);
            const size_t tail = m_tail.load(std::memory_order_acquire);
            return (head + N - tail) % N;
        }


        bool empty() const
        {
            return m_tail.load(std::memory_order_acquire) == m_head.load(std::memory_order_acquire);
        }


        bool full() const
        {
            return (m_head.load(std::memory_order_acquire) + 1) % N == m_tail.load(std::memory_order_acquire);
        }

        // Only while neither side is active (e.g. before the interrupt is enabled)
        void clear()
        {
            m_head.store(0, std::memory_order_relaxed);
            m_tail.store(0, std::memory_order_relaxed);
        }


    private:
        static_assert(std::atomic<size_t>::is_always_lock_free, "indices must be lock-free atomics");

        std::array<T, N> m_buffer;
        std::atomic<size_t> m_head;
        std::atomic<size_t> m_tail;
};

#endif
#endif // INC_RING_BUFFER_HPP
