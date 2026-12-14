/**
 * @file rtos_internals.hpp
 * @brief C++ wrappers for miscellaneous FreeRTOS helper APIs.
 */

#ifndef RTOS_WRAPPERS_INTERNALS_HPP
#define RTOS_WRAPPERS_INTERNALS_HPP

#include "FreeRTOS.h"

#include <chrono>
#include <type_traits>
#include <limits>
#include <concepts>
#include <ratio>

namespace FreeRTOS::internals {

using TickPeriod = std::ratio<1, configTICK_RATE_HZ>;

/** @brief A duration whose integral units are exact multiples of a FreeRTOS tick. */
template <typename Rep, typename Period>
concept ValidTickDuration = std::integral<Rep> && (std::ratio_divide<Period, TickPeriod>::den == 1);

/** @brief A trivially copyable and non-volatile type. */
template<typename T>
concept Sendable = std::is_trivially_copyable_v<T> && !std::is_volatile_v<T>;

/** @brief A trivially copyable, mutable, and non-volatile type. */
template<typename T>
concept Receivable = Sendable<T> && !std::is_const_v<T>;

/** @brief Converts an exact tick duration to FreeRTOS ticks. */
template <typename Rep, typename Period> requires ValidTickDuration<Rep, Period>
[[nodiscard]] constexpr TickType_t to_ticks(const std::chrono::duration<Rep, Period> duration) {
    using TickDuration = std::chrono::duration<TickType_t, TickPeriod>;
    return std::chrono::duration_cast<TickDuration>(duration).count();
}

}  // namespace FreeRTOS::internals

#endif // RTOS_WRAPPERS_INTERNALS_HPP