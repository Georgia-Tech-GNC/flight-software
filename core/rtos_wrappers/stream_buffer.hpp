/**
 * @file stream_buffer.hpp
 * @brief C++ wrappers for FreeRTOS stream buffer APIs.
 */

#ifndef RTOS_WRAPPERS_STREAM_BUFFER_HPP
#define RTOS_WRAPPERS_STREAM_BUFFER_HPP

#include "FreeRTOS.h"
#include "stream_buffer.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <chrono>
#include "rtos_internals.hpp"

#if defined(configUSE_STREAM_BUFFERS) && configUSE_STREAM_BUFFERS != 1
    #error "FreeRTOS stream buffers are disabled"
#endif


namespace FreeRTOS {

/**
 * @brief Statically allocated wrapper for a FreeRTOS stream or stream batching buffer.
 *
 * @tparam BufferSizeBytes Size of the internal storage array (with one byte reserved for FreeRTOS overhead)
 */
template <std::size_t BufferSizeBytes> requires (BufferSizeBytes > 1)
class StreamBuffer {
private:
    StreamBufferHandle_t native_handle = nullptr;
    StaticStreamBuffer_t buffer_metadata;
    std::uint8_t storage_area[BufferSizeBytes];

public:
    StreamBuffer() = default;
    StreamBuffer(const StreamBuffer&) = delete;
    StreamBuffer& operator=(const StreamBuffer&) = delete;
    StreamBuffer(StreamBuffer&&) = delete;
    StreamBuffer& operator=(StreamBuffer&&) = delete;

    /**
     * @brief Creates a stream buffer using the wrapper's static storage.
     * @warning Must not be called from an ISR.
     * @see xStreamBufferCreateStatic()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/02-xStreamBufferCreateStatic">FreeRTOS xStreamBufferCreateStatic documentation</a>
     */
    [[nodiscard]] bool create(std::size_t trigger_level) {
        native_handle = xStreamBufferCreateStatic(BufferSizeBytes, trigger_level, storage_area, &buffer_metadata);
        return native_handle != nullptr;
    }

    /**
     * @brief Creates a stream batching buffer using the wrapper's static storage.
     *
     * Unlike a normal stream buffer, a batching buffer will block receive calls on
     * non-empty buffers until its trigger level is exceeded or the timeout expires.
     *
     * @warning Must not be called from an ISR.
     * @see xStreamBatchingBufferCreateStatic()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/19-xStreamBatchingBufferCreateStatic">FreeRTOS xStreamBatchingBufferCreateStatic documentation</a>
     */
    [[nodiscard]] bool create_batched(std::size_t trigger_level) {
        native_handle = xStreamBatchingBufferCreateStatic(BufferSizeBytes, trigger_level, storage_area, &buffer_metadata);
        return native_handle != nullptr;
    }

    /** @brief Returns whether the stream buffer has been created and not destroyed through this wrapper. */
    [[nodiscard]] bool was_created() const { return native_handle != nullptr; }

    /** @brief Returns the native FreeRTOS stream buffer handle. */
    [[nodiscard]] StreamBufferHandle_t get_native_handle() const { return native_handle; }

    /**
     * @brief Deletes the stream buffer and clears the wrapper's native handle.
     * @warning Must not be called from an ISR.
     * @see vStreamBufferDelete()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/07-vStreamBufferDelete">FreeRTOS vStreamBufferDelete documentation</a>
     */
    void destroy() {
        vStreamBufferDelete(native_handle);
        native_handle = nullptr;
    }

    /**
     * @brief Returns the number of bytes currently available to receive.
     * @warning Must not be called from an ISR.
     * @see xStreamBufferBytesAvailable()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/08-xStreamBufferBytesAvailable">FreeRTOS xStreamBufferBytesAvailable documentation</a>
     */
    [[nodiscard]] std::size_t bytes_available() const { return xStreamBufferBytesAvailable(native_handle); }

    /**
     * @brief Returns the number of bytes currently available for sending.
     * @warning Must not be called from an ISR.
     * @see xStreamBufferSpacesAvailable()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/09-xStreamBufferSpacesAvailable">FreeRTOS xStreamBufferSpacesAvailable documentation</a>
     */
    [[nodiscard]] std::size_t space_available() const { return xStreamBufferSpacesAvailable(native_handle); }

    /**
     * @brief Returns whether the stream buffer is empty.
     * @warning Must not be called from an ISR.
     * @see xStreamBufferIsEmpty()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/12-xStreamBufferIsEmpty">FreeRTOS xStreamBufferIsEmpty documentation</a>
     */
    [[nodiscard]] bool is_empty() const { return xStreamBufferIsEmpty(native_handle) == pdTRUE; }

    /**
     * @brief Returns whether the stream buffer is full.
     * @warning Must not be called from an ISR.
     * @see xStreamBufferIsFull()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/13-xStreamBufferIsFull">FreeRTOS xStreamBufferIsFull documentation</a>
     */
    [[nodiscard]] bool is_full() const { return xStreamBufferIsFull(native_handle) == pdTRUE; }

    /**
     * @brief Returns the task notification index used by the stream buffer.
     * @warning Must not be called from an ISR.
     * @see uxStreamBufferGetStreamBufferNotificationIndex()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/16-uxStreamBufferGetStreamBufferNotificationIndex">FreeRTOS uxStreamBufferGetStreamBufferNotificationIndex documentation</a>
     */
    [[nodiscard]] UBaseType_t get_notification_index() const {
        return uxStreamBufferGetStreamBufferNotificationIndex(native_handle);
    }

    /**
     * @brief Sets the task notification index used by the stream buffer.
     * @warning Must not be called from an ISR.
     * @see vStreamBufferSetStreamBufferNotificationIndex()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/17-vStreamBufferSetStreamBufferNotificationIndex">FreeRTOS vStreamBufferSetStreamBufferNotificationIndex documentation</a>
     */
    template <UBaseType_t Index> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
    void set_notification_index() { vStreamBufferSetStreamBufferNotificationIndex(native_handle, Index); }

    /**
     * @brief Sets the stream buffer's trigger level.
     * @warning Must not be called from an ISR.
     * @see xStreamBufferSetTriggerLevel()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/10-xStreamBufferSetTriggerLevel">FreeRTOS xStreamBufferSetTriggerLevel documentation</a>
     */
    [[nodiscard]] bool set_trigger_level(std::size_t trigger_level) {
        return xStreamBufferSetTriggerLevel(native_handle, trigger_level) == pdTRUE;
    }

    /**
     * @brief Resets the stream buffer to its empty state.
     * @warning Call only from task context; use reset_from_isr() from an ISR.
     * @note Returns `false` without resetting the buffer if a task is blocked on it.
     * @see xStreamBufferReset()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/11-xStreamBufferReset">FreeRTOS xStreamBufferReset documentation</a>
     */
    [[nodiscard]] bool reset() { return xStreamBufferReset(native_handle) == pdPASS; }

    /**
     * @brief Resets the stream buffer to its empty state from an ISR.
     * @warning Call only from ISR context; use reset() from task context.
     * @note Returns `false` without resetting the buffer if a task is blocked on it.
     * @see xStreamBufferResetFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/14-xStreamBufferResetFromISR">FreeRTOS xStreamBufferResetFromISR documentation</a>
     */
    [[nodiscard]] bool reset_from_isr() { return xStreamBufferResetFromISR(native_handle) == pdPASS; }

    /**
     * @brief Sends bytes from a span to the stream buffer.
     *
     * A span can be constructed from a C array with `std::span{array}`, or as a view
     * to a single object with `std::span{&object, 1}`. It is recommended to use user
     * defined time literals for specifying timeouts (add `using namespace std::chrono_literals;`)
     *
     * @code{.cpp}
     * using namespace std::chrono_literals;
     * std::uint8_t bytes[32]{};
     * const std::size_t sent_bytes = buffer.send(std::span{bytes}, 10ms);
     * @endcode
     *
     * @warning Call only from task context; use send_from_isr() from an ISR.
     * @see xStreamBufferSend()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/03-xStreamBufferSend">FreeRTOS xStreamBufferSend documentation</a>
     */
    template<typename T, std::size_t N, typename Rep, typename Period>
    requires (internals::Sendable<T> && internals::ValidTickDuration<Rep, Period>)
    [[nodiscard]] std::size_t send(std::span<T, N> data, const std::chrono::duration<Rep, Period> duration) {
        return xStreamBufferSend(native_handle, data.data(), data.size_bytes(), internals::to_ticks(duration));
    }

    /**
     * @brief Sends bytes from a span to the stream buffer from an ISR.
     *
     * A span can be constructed from a C array with `std::span{array}`, or as a view
     * to a single object with `std::span{&object, 1}`.
     *
     * @code{.cpp}
     * std::uint8_t bytes[32]{};
     * BaseType_t higher_priority_task_woken = pdFALSE;
     * const std::size_t sent_bytes = buffer.send_from_isr(std::span{bytes}, higher_priority_task_woken);
     * @endcode
     *
     * @warning Call only from ISR context; use send() from task context.
     * @see xStreamBufferSendFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/04-xStreamBufferSendFromISR">FreeRTOS xStreamBufferSendFromISR documentation</a>
     */
    template<typename T, std::size_t N> requires (internals::Sendable<T>)
    [[nodiscard]] std::size_t send_from_isr(std::span<T, N> data, BaseType_t& higher_priority_task_woken) {
        return xStreamBufferSendFromISR(native_handle, data.data(), data.size_bytes(), &higher_priority_task_woken);
    }

    /**
     * @brief Receives bytes from the stream buffer into a span.
     *
     * A span can be constructed from a C array with `std::span{array}`, or as a view
     * to a single object with `std::span{&object, 1}`. It is recommended to use user
     * defined time literals for specifying timeouts (add `using namespace std::chrono_literals;`)
     *
     * @code{.cpp}
     * using namespace std::chrono_literals;
     * std::uint8_t bytes[32]{};
     * const std::size_t received_bytes = buffer.receive(std::span{bytes}, 10ms);
     * @endcode
     *
     * @warning Call only from task context; use receive_from_isr() from an ISR.
     * @see xStreamBufferReceive()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/05-xStreamBufferReceive">FreeRTOS xStreamBufferReceive documentation</a>
     */
    template<typename T, std::size_t N, typename Rep, typename Period>
    requires (internals::Receivable<T> && internals::ValidTickDuration<Rep, Period>)
    [[nodiscard]] std::size_t receive(std::span<T, N> data, const std::chrono::duration<Rep, Period> duration) {
        return xStreamBufferReceive(native_handle, data.data(), data.size_bytes(), internals::to_ticks(duration));
    }

    /**
     * @brief Receives bytes from the stream buffer into a span from an ISR.
     *
     * A span can be constructed from a C array with `std::span{array}`, or as a view
     * to a single object with `std::span{&object, 1}`.
     *
     * @code{.cpp}
     * std::uint8_t bytes[32]{};
     * BaseType_t higher_priority_task_woken = pdFALSE;
     * const std::size_t received_bytes = buffer.receive_from_isr(std::span{bytes}, higher_priority_task_woken);
     * @endcode
     *
     * @warning Call only from ISR context; use receive() from task context.
     * @see xStreamBufferReceiveFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/06-xStreamBufferReceiveFromISR">FreeRTOS xStreamBufferReceiveFromISR documentation</a>
     */
    template<typename T, std::size_t N> requires (internals::Receivable<T>)
    [[nodiscard]] std::size_t receive_from_isr(std::span<T, N> data, BaseType_t& higher_priority_task_woken) {
        return xStreamBufferReceiveFromISR(native_handle, data.data(), data.size_bytes(), &higher_priority_task_woken);
    }
};

}  // namespace FreeRTOS

#endif  // RTOS_WRAPPERS_STREAM_BUFFER_HPP
