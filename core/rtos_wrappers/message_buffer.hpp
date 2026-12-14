/**
 * @file message_buffer.hpp
 * @brief C++ wrappers for FreeRTOS message buffer APIs.
 */

#ifndef RTOS_WRAPPERS_MESSAGE_BUFFER_HPP
#define RTOS_WRAPPERS_MESSAGE_BUFFER_HPP

#include "FreeRTOS.h"
#include "message_buffer.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <chrono>
#include <type_traits>
#include <memory>
#include "rtos_internals.hpp"

#if defined(configUSE_STREAM_BUFFERS) && configUSE_STREAM_BUFFERS != 1
    #error "FreeRTOS stream buffers are disabled"
#endif

namespace FreeRTOS::internals {

/**
 * @brief Shared static storage and operations for message buffer wrappers.
 *
 * This class is not intended to be instantiated directly.
 * @see DynamicMessageBuffer
 * @see TypedMessageBuffer
 *
 * @tparam BufferSizeBytes Size of the internal FreeRTOS storage array in bytes. Note that one
 *                         byte, plus another sizeof(configMESSAGE_BUFFER_LENGTH_TYPE) bytes per
 *                         packet is reserved for FreeRTOS overhead
 */
template <std::size_t BufferSizeBytes> requires (BufferSizeBytes > 1 + sizeof(configMESSAGE_BUFFER_LENGTH_TYPE))
class BaseMessageBuffer {
protected:
    MessageBufferHandle_t native_handle = nullptr;
    StaticMessageBuffer_t buffer_metadata;
    std::uint8_t storage_area[BufferSizeBytes];

    BaseMessageBuffer() = default; // Prevent instantiation of base class

public:
    BaseMessageBuffer(const BaseMessageBuffer&) = delete;
    BaseMessageBuffer& operator=(const BaseMessageBuffer&) = delete;
    BaseMessageBuffer(BaseMessageBuffer&&) = delete;
    BaseMessageBuffer& operator=(BaseMessageBuffer&&) = delete;

    /**
     * @brief Creates a message buffer using the wrapper's static storage.
     * @warning Must not be called from an ISR.
     * @see xMessageBufferCreateStatic()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/02-xMessageBufferCreateStatic">FreeRTOS xMessageBufferCreateStatic documentation</a>
     */
    [[nodiscard]] bool create() {
        native_handle = xMessageBufferCreateStatic(BufferSizeBytes, storage_area, &buffer_metadata);
        return native_handle != nullptr;
    }

    /** @brief Returns whether the message buffer has been created and not destroyed through this wrapper. */
    [[nodiscard]] bool was_created() const { return native_handle != nullptr; }

    /** @brief Returns the native FreeRTOS message buffer handle. */
    [[nodiscard]] MessageBufferHandle_t get_native_handle() const { return native_handle; }

    /**
     * @brief Deletes the message buffer and clears the wrapper's native handle.
     * @warning Must not be called from an ISR.
     * @see vMessageBufferDelete()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/07-vMessageBufferDelete">FreeRTOS vMessageBufferDelete documentation</a>
     */
    void destroy() {
        vMessageBufferDelete(native_handle);
        native_handle = nullptr;
    }

    /**
     * @brief Returns the number of bytes currently available for sending.
     *
     * Note that of the remaining space, sizeof(configMESSAGE_BUFFER_LENGTH_TYPE) bytes
     * are reserved per additional packet and cannot be used by data
     *
     * @warning Must not be called from an ISR.
     * @see xMessageBufferSpacesAvailable()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/08-xMessageBufferSpacesAvailable">FreeRTOS xMessageBufferSpacesAvailable documentation</a>
     */
    [[nodiscard]] std::size_t space_available() const { return xMessageBufferSpacesAvailable(native_handle); }

    /**
     * @brief Returns the size in bytes of the next message waiting to be received.
     * @warning Must not be called from an ISR.
     * @see xMessageBufferNextLengthBytes()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/00-RTOS-message-buffer-API">FreeRTOS message buffer API documentation</a>
     */
    [[nodiscard]] std::size_t next_length_bytes() const { return xMessageBufferNextLengthBytes(native_handle); }

    /**
     * @brief Resets the message buffer to its empty state.
     * @warning Call only from task context; use reset_from_isr() from an ISR.
     * @note Returns `false` without resetting the buffer if a task is blocked on it.
     * @see xMessageBufferReset()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/09-xMessageBufferReset">FreeRTOS xMessageBufferReset documentation</a>
     */
    [[nodiscard]] bool reset() { return xMessageBufferReset(native_handle) == pdPASS; }

    /**
     * @brief Resets the message buffer to its empty state from an ISR.
     * @warning Call only from ISR context; use reset() from task context.
     * @note Returns `false` without resetting the buffer if a task is blocked on it.
     * @see xMessageBufferResetFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/12-xMessageBufferResetFromISR">FreeRTOS xMessageBufferResetFromISR documentation</a>
     */
    [[nodiscard]] bool reset_from_isr() { return xMessageBufferResetFromISR(native_handle) == pdPASS; }

    /**
     * @brief Returns whether the message buffer is empty.
     * @warning Must not be called from an ISR.
     * @see xMessageBufferIsEmpty()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/10-xMessageBufferIsEmpty">FreeRTOS xMessageBufferIsEmpty documentation</a>
     */
    [[nodiscard]] bool is_empty() const { return xMessageBufferIsEmpty(native_handle) == pdTRUE; }

    /**
     * @brief Returns whether the message buffer is full.
     * @warning Must not be called from an ISR.
     * @see xMessageBufferIsFull()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/11-xMessageBufferIsFull">FreeRTOS xMessageBufferIsFull documentation</a>
     */
    [[nodiscard]] bool is_full() const { return xMessageBufferIsFull(native_handle) == pdTRUE; }

    /**
     * @brief Returns the task notification index used by the message buffer.
     * @warning Must not be called from an ISR.
     * @see uxStreamBufferGetStreamBufferNotificationIndex()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/16-uxStreamBufferGetStreamBufferNotificationIndex">FreeRTOS uxStreamBufferGetStreamBufferNotificationIndex documentation</a>
     */
    [[nodiscard]] UBaseType_t get_notification_index() const {
        // This is not a typo, somewhat confusingly the API here is shared with StreamBuffers
        return uxStreamBufferGetStreamBufferNotificationIndex(native_handle);
    }

    /**
     * @brief Sets the task notification index used by the message buffer.
     * @warning Must not be called from an ISR.
     * @see vStreamBufferSetStreamBufferNotificationIndex()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/08-Stream-buffers/17-vStreamBufferSetStreamBufferNotificationIndex">FreeRTOS vStreamBufferSetStreamBufferNotificationIndex documentation</a>
     */
    template <UBaseType_t Index> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
    void set_notification_index() { vStreamBufferSetStreamBufferNotificationIndex(native_handle, Index); }
};

} // namespace FreeRTOS::internals

namespace FreeRTOS {

/**
 * @brief Statically allocated message buffer for messages of varying types and sizes.
 *
 * "Dynamic" in this context refers to the fact that this message buffer allows for the
 * transmission of variably sized packets. For sending only a single fixed type, strongly
 * consider using TypedMessageBuffer instead for better typechecking guarantees.
 *
 * @see TypedMessageBuffer
 *
 * @tparam BufferSizeBytes Size of the internal FreeRTOS storage array in bytes. Note that one
 *                         byte, plus another sizeof(configMESSAGE_BUFFER_LENGTH_TYPE) bytes per
 *                         packet is reserved for FreeRTOS overhead
 */
template <std::size_t BufferSizeBytes>
class DynamicMessageBuffer : public internals::BaseMessageBuffer<BufferSizeBytes> { // TODO: is there a better name for this?
private:
    using internals::BaseMessageBuffer<BufferSizeBytes>::native_handle;

public:
    /**
     * @brief Sends one message containing the bytes viewed by a span.
     *
     * A span can be constructed from a C array with `std::span{array}`, or as a view
     * to a single object with `std::span{&object, 1}`. It is recommended to use user
     * defined time literals for specifying timeouts (add `using namespace std::chrono_literals;`)
     *
     * @code{.cpp}
     * using namespace std::chrono_literals;
     * std::uint8_t bytes[32]{};
     * const bool sent = buffer.send(std::span{bytes}, 10ms);
     * @endcode
     *
     * @warning Call only from task context; use send_from_isr() from an ISR.
     * @see xMessageBufferSend()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/03-xMessageBufferSend">FreeRTOS xMessageBufferSend documentation</a>
     */
    template<typename T, std::size_t N, typename Rep, typename Period>
    requires (internals::Sendable<T> && internals::ValidTickDuration<Rep, Period>)
    bool send(std::span<T, N> data, const std::chrono::duration<Rep, Period> duration) {
        return xMessageBufferSend(
            native_handle, data.data(), data.size_bytes(), internals::to_ticks(duration)) != 0;
    }

    /**
     * @brief Sends one message containing the bytes viewed by a span from an ISR.
     *
     * A span can be constructed from a C array with `std::span{array}`, or as a view
     * to a single object with `std::span{&object, 1}`.
     *
     * @code{.cpp}
     * std::uint8_t bytes[32]{};
     * BaseType_t higher_priority_task_woken = pdFALSE;
     * const bool sent = buffer.send_from_isr(std::span{bytes}, higher_priority_task_woken);
     * @endcode
     *
     * @warning Call only from ISR context; use send() from task context.
     * @see xMessageBufferSendFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/04-xMessageBufferSendFromISR">FreeRTOS xMessageBufferSendFromISR documentation</a>
     */
    template<typename T, std::size_t N> requires (internals::Sendable<T>)
    bool send_from_isr(std::span<T, N> data, BaseType_t& higher_priority_task_woken) {
        return xMessageBufferSendFromISR(
            native_handle, data.data(), data.size_bytes(), &higher_priority_task_woken) != 0;
    }

    /**
     * @brief Receives one message into the storage viewed by a span.
     *
     * A span can be constructed from a C array with `std::span{array}`, or as a view
     * to a single object with `std::span{&object, 1}`. It is recommended to use user
     * defined time literals for specifying timeouts (add `using namespace std::chrono_literals;`)
     *
     * @code{.cpp}
     * using namespace std::chrono_literals;
     * std::uint8_t bytes[32]{};
     * const std::size_t received = buffer.receive(std::span{bytes}, 10ms);
     * @endcode
     *
     * @warning Call only from task context; use receive_from_isr() from an ISR.
     * @see xMessageBufferReceive()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/05-xMessageBufferReceive">FreeRTOS xMessageBufferReceive documentation</a>
     */
    template<typename T, std::size_t N, typename Rep, typename Period>
    requires (internals::Receivable<T> && internals::ValidTickDuration<Rep, Period>)
    [[nodiscard]] std::size_t receive(std::span<T, N> data, const std::chrono::duration<Rep, Period> duration) {
        return xMessageBufferReceive(native_handle, data.data(), data.size_bytes(), internals::to_ticks(duration));
    }

    /**
     * @brief Receives one message into the storage viewed by a span from an ISR.
     *
     * A span can be constructed from a C array with `std::span{array}`, or as a view
     * to a single object with `std::span{&object, 1}`.
     *
     * @code{.cpp}
     * std::uint8_t bytes[32]{};
     * BaseType_t higher_priority_task_woken = pdFALSE;
     * const std::size_t received = buffer.receive_from_isr(std::span{bytes}, higher_priority_task_woken);
     * @endcode
     *
     * @warning Call only from ISR context; use receive() from task context.
     * @see xMessageBufferReceiveFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/06-xMessageBufferReceiveFromISR">FreeRTOS xMessageBufferReceiveFromISR documentation</a>
     */
    template<typename T, std::size_t N> requires (internals::Receivable<T>)
    [[nodiscard]] std::size_t receive_from_isr(std::span<T, N> data, BaseType_t& higher_priority_task_woken) {
        return xMessageBufferReceiveFromISR(native_handle, data.data(), data.size_bytes(), &higher_priority_task_woken);
    }
};

/**
 * @brief Statically allocated message buffer for messages of a single fixed type.
 *
 * "Typed" in this context refers to the fact that this message buffer allows for only
 * a single fixed type/size of packet to be sent. If variable-sized packet support is
 * needed, use DynamicMessageBuffer instead.
 *
 * Note that it is still technically possible to send arbitrary packets by accessing
 * the underlying native handle and using the FreeRTOS C API, but doing so is not a
 * supported behavior of this class and is strongly inadvisable.
 *
 * @see DynamicMessageBuffer
 *
 * @tparam T Type of message stored in the buffer.
 * @tparam N Maximum number of **messages** that can be stored at once.
 */
template<internals::Receivable T, std::size_t N> requires (N > 0)
class TypedMessageBuffer : public internals::BaseMessageBuffer<(sizeof(T) + sizeof(configMESSAGE_BUFFER_LENGTH_TYPE)) * N + 1> {
private:
    using internals::BaseMessageBuffer<(sizeof(T) + sizeof(configMESSAGE_BUFFER_LENGTH_TYPE)) * N + 1>::native_handle;

public:
    /**
     * @brief Sends one object as a message
     * @note It is recommended to use user defined time literals for specifying timeouts
     *       (add `using namespace std::chrono_literals;` and specify timeouts such as `25ms`).
     * @warning Call only from task context; use send_from_isr() from an ISR.
     * @see xMessageBufferSend()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/03-xMessageBufferSend">FreeRTOS xMessageBufferSend documentation</a>
     */
    template<typename Rep, typename Period> requires (internals::ValidTickDuration<Rep, Period>)
    bool send(const T& data, const std::chrono::duration<Rep, Period> duration) {
        return xMessageBufferSend(native_handle, std::addressof(data), sizeof(T), internals::to_ticks(duration)) != 0;
    }

    /**
     * @brief Sends one object as a message from an ISR.
     * @warning Call only from ISR context; use send() from task context.
     * @see xMessageBufferSendFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/04-xMessageBufferSendFromISR">FreeRTOS xMessageBufferSendFromISR documentation</a>
     */
    bool send_from_isr(const T& data, BaseType_t& higher_priority_task_woken) {
        return xMessageBufferSendFromISR(
            native_handle, std::addressof(data), sizeof(T), &higher_priority_task_woken) != 0;
    }

    /**
     * @brief Receives one message into an object
     * @note It is recommended to use user defined time literals for specifying timeouts
     *       (add `using namespace std::chrono_literals;` and specify timeouts such as `25ms`).
     * @warning Call only from task context; use receive_from_isr() from an ISR.
     * @see xMessageBufferReceive()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/05-xMessageBufferReceive">FreeRTOS xMessageBufferReceive documentation</a>
     */
    template<typename Rep, typename Period> requires (internals::ValidTickDuration<Rep, Period>)
    [[nodiscard]] bool receive(T& data, const std::chrono::duration<Rep, Period> duration) {
        return xMessageBufferReceive(
            native_handle, std::addressof(data), sizeof(T), internals::to_ticks(duration)) == sizeof(T);
    }

    /**
     * @brief Receives one message into an object from an ISR.
     * @warning Call only from ISR context; use receive() from task context.
     * @see xMessageBufferReceiveFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/09-Message-buffers/06-xMessageBufferReceiveFromISR">FreeRTOS xMessageBufferReceiveFromISR documentation</a>
     */
    [[nodiscard]] bool receive_from_isr(T& data, BaseType_t& higher_priority_task_woken) {
        return xMessageBufferReceiveFromISR(
            native_handle, std::addressof(data), sizeof(T), &higher_priority_task_woken) == sizeof(T);
    }
};

} // namespace FreeRTOS

#endif // RTOS_WRAPPERS_MESSAGE_BUFFER_HPP
