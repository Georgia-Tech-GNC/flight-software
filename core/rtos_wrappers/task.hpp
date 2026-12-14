/**
 * @file task.hpp
 * @brief C++ wrappers for FreeRTOS task APIs.
 */

#ifndef RTOS_WRAPPERS_TASK_HPP
#define RTOS_WRAPPERS_TASK_HPP

#include "FreeRTOS.h"
#include "task.h"

#include <utility>
#include <cstdint>
#include <chrono>
#include "rtos_internals.hpp"


namespace FreeRTOS {

/** @brief Selects how a notification count is consumed. */
enum class NotifyTakeMode {
    ClearOnExit,     ///< Clear the notification count to zero on exit.
    DecrementOnExit  ///< Decrement the notification count by one on exit.
};

namespace this_task {

#if (INCLUDE_vTaskDelay == 1)
/**
 * @brief Delays the calling task for the specified duration
 * @note It is recommended to use user defined time literals for specifying timeouts
 *       (add `using namespace std::chrono_literals;` and specify timeouts such as `25ms`).
 * @warning Call only from task context.
 * @see vTaskDelay()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/01-vTaskDelay">FreeRTOS vTaskDelay documentation</a>
 */
template <typename Rep, typename Period> requires (internals::ValidTickDuration<Rep, Period>)
inline void delay(const std::chrono::duration<Rep, Period> duration) {
    vTaskDelay(internals::to_ticks(duration));
}
#endif

#if (INCLUDE_xTaskDelayUntil == 1)
/**
 * @brief Delays the calling task until its next periodic wake time.
 * @note It is recommended to use user defined time literals for specifying timeouts
 *       (add `using namespace std::chrono_literals;` and specify timeouts such as `25ms`)
 * @warning Call only from task context.
 * @see xTaskDelayUntil()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/03-xTaskDelayUntil">FreeRTOS xTaskDelayUntil documentation</a>
 */
template <typename Rep, typename Period> requires (internals::ValidTickDuration<Rep, Period>)
[[nodiscard]] inline bool delay_until(TickType_t& last_wake_time, const std::chrono::duration<Rep, Period> duration) {
    return xTaskDelayUntil(&last_wake_time, internals::to_ticks(duration)) == pdTRUE;
}

/**
 * @brief Periodically delays the calling task and catches up missed periods
 * @note It is recommended to use user defined time literals for specifying timeouts
 *       (add `using namespace std::chrono_literals;` and specify timeouts such as `25ms`).
 * @warning Call only from task context.
 * @see xTaskPeriodicDelay()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/04-xTaskPeriodicDelay">FreeRTOS xTaskPeriodicDelay documentation</a>
 */
template <typename Rep, typename Period> requires (internals::ValidTickDuration<Rep, Period>)
[[nodiscard]] inline TickType_t delay_periodic(
    TickType_t& last_wake_time, const std::chrono::duration<Rep, Period> duration
) {
    return xTaskPeriodicDelay(&last_wake_time, internals::to_ticks(duration));
}
#endif

#if (INCLUDE_vTaskDelete == 1)
/**
 * @brief Deletes the calling task.
 * @warning Call only from task context.
 * @see vTaskDelete()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/01-Task-creation/03-vTaskDelete">FreeRTOS vTaskDelete documentation</a>
 */
[[noreturn]] inline void destroy() {
    vTaskDelete(nullptr);
    std::unreachable();
}
#endif

#if (INCLUDE_vTaskSuspend == 1)
/**
 * @brief Suspends the calling task.
 * @warning Call only from task context.
 * @see vTaskSuspend()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/07-vTaskSuspend">FreeRTOS vTaskSuspend documentation</a>
 */
inline void suspend() { vTaskSuspend(nullptr); }
#endif

#if (INCLUDE_uxTaskPriorityGet == 1)
/**
 * @brief Returns the calling task's current priority.
 * @warning Call only from task context; use get_priority_from_isr() from an ISR.
 * @see uxTaskPriorityGet()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/05-uxTaskPriorityGet">FreeRTOS uxTaskPriorityGet documentation</a>
 */
[[nodiscard]] inline UBaseType_t get_priority() { return uxTaskPriorityGet(nullptr); }

/**
 * @brief Returns the interrupted task's current priority from an ISR.
 * @warning Call only from ISR context; use get_priority() from task context.
 * @see uxTaskPriorityGetFromISR()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/11-uxTaskPriorityGetFromISR">FreeRTOS uxTaskPriorityGetFromISR documentation</a>
 */
[[nodiscard]] inline UBaseType_t get_priority_from_isr() { return uxTaskPriorityGetFromISR(nullptr); }
#endif

#if (INCLUDE_vTaskPrioritySet == 1)
/**
 * @brief Sets the calling task's priority.
 * @warning Call only from task context.
 * @see vTaskPrioritySet()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/06-vTaskPrioritySet">FreeRTOS vTaskPrioritySet documentation</a>
 */
inline void set_priority(const UBaseType_t new_priority) { vTaskPrioritySet(nullptr, new_priority); }
#endif

#if !defined(configUSE_TASK_NOTIFICATIONS) || (configUSE_TASK_NOTIFICATIONS == 1)

/**
 * @brief Takes a notification from the calling task
 * @note It is recommended to use user defined time literals for specifying timeouts
 *       (add `using namespace std::chrono_literals;` and specify timeouts such as `25ms`).
 * @warning Call only from task context.
 * @see ulTaskNotifyTakeIndexed()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/03-ulTaskNotifyTake">FreeRTOS ulTaskNotifyTake documentation</a>
 */
template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY, typename Rep, typename Period>
    requires (internals::ValidTickDuration<Rep, Period> && Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
[[nodiscard]] inline std::uint32_t notify_take(
    const NotifyTakeMode mode, const std::chrono::duration<Rep, Period> max_delay
) {
    const BaseType_t clear_count = (mode == NotifyTakeMode::ClearOnExit) ? pdTRUE : pdFALSE;
    return ulTaskNotifyTakeIndexed(Index, clear_count, internals::to_ticks(max_delay));
}

/**
 * @brief Waits for a notification on the calling task
 * @note It is recommended to use user defined time literals for specifying timeouts
 *       (add `using namespace std::chrono_literals;` and specify timeouts such as `25ms`).
 * @warning Call only from task context.
 * @see xTaskNotifyWaitIndexed()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/08-xTaskNotifyWait">FreeRTOS xTaskNotifyWait documentation</a>
 */
template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY, typename Rep, typename Period>
    requires (internals::ValidTickDuration<Rep, Period> && Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
[[nodiscard]] inline bool notify_wait(
    const std::uint32_t bits_to_clear_on_entry, const std::uint32_t bits_to_clear_on_exit,
    std::uint32_t& notification_value, const std::chrono::duration<Rep, Period> max_delay
) {
    return xTaskNotifyWaitIndexed(Index, bits_to_clear_on_entry, bits_to_clear_on_exit, &notification_value, internals::to_ticks(max_delay)) == pdTRUE;
}

/**
 * @brief Clears a pending notification state on the calling task.
 * @warning Call only from task context.
 * @see xTaskNotifyStateClearIndexed()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/09-xTaskNotifyStateClear">FreeRTOS xTaskNotifyStateClear documentation</a>
 */
template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
[[nodiscard]] inline bool notify_state_clear() {
    return xTaskNotifyStateClearIndexed(nullptr, Index) == pdTRUE;
}

/**
 * @brief Clears bits in a notification value on the calling task.
 * @warning Call only from task context.
 * @see ulTaskNotifyValueClearIndexed()
 * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/10-ulTaskNotifyValueClear">FreeRTOS ulTaskNotifyValueClear documentation</a>
 */
template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
[[nodiscard]] inline std::uint32_t notify_value_clear(const std::uint32_t bits_to_clear) {
    return ulTaskNotifyValueClearIndexed(nullptr, Index, bits_to_clear);
}
#endif

}  // namespace this_task

#if !defined(configUSE_TASK_NOTIFICATIONS) || (configUSE_TASK_NOTIFICATIONS == 1)
/** @brief Type-safe values corresponding to FreeRTOS eNotifyAction values. */
enum class NotifyAction {
    NoAction = eNoAction,  ///< Mark the notification pending without changing its value.
    SetBits = eSetBits,    ///< Bitwise OR the supplied bits into the notification value.
    Increment = eIncrement,  ///< Increment the notification value.
    SetValueWithOverwrite = eSetValueWithOverwrite,  ///< Set the value even if a notification is pending.
    SetValueWithoutOverwrite = eSetValueWithoutOverwrite  ///< Set the value only if no notification is pending.
};
#endif

/** @brief Wrapper for internal FreeRTOS static task data, stack, and methods.
 *
 * @tparam StackDepth   Stack size in words (see sizeof StackType_t)
 */
template <configSTACK_DEPTH_TYPE StackDepth> requires (StackDepth >= configMINIMAL_STACK_SIZE)
class Task {
    TaskHandle_t native_handle = nullptr;
    StaticTask_t task_metadata;
    StackType_t task_stack[StackDepth];

public:
    Task() = default;
    Task(const Task&) = delete;
    Task& operator=(const Task&) = delete;
    Task(Task&&) = delete;
    Task& operator=(Task&&) = delete;

    /**
     * @brief Creates the task using this object's static storage.
     * @warning Must not be called from an ISR.
     * @see xTaskCreateStatic()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/01-Task-creation/02-xTaskCreateStatic">FreeRTOS xTaskCreateStatic documentation</a>
     */
    [[nodiscard]] bool create(
        TaskFunction_t task_code, const char* const name,
        const UBaseType_t priority, void* const parameters = nullptr
    ) {
        native_handle = xTaskCreateStatic(task_code, name, StackDepth, parameters, priority, task_stack, &task_metadata);
        return native_handle != nullptr;
    }

    /** @brief Returns whether the task has been created and not destroyed through this wrapper. */
    [[nodiscard]] bool was_created() const { return native_handle != nullptr; }

    /** @brief Returns a read-only native FreeRTOS task handle. */
    [[nodiscard]] ConstTaskHandle_t get_native_handle() const { return native_handle; }

#if (INCLUDE_vTaskDelete == 1)
    /**
     * @brief Deletes the task.
     * @warning Must not be called from an ISR.
     * @see vTaskDelete()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/01-Task-creation/03-vTaskDelete">FreeRTOS vTaskDelete documentation</a>
     */
    void destroy() {
        const TaskHandle_t handle = native_handle;
        native_handle = nullptr;
        vTaskDelete(handle);
    }
#endif

#if (INCLUDE_vTaskSuspend == 1)
    /**
     * @brief Suspends the task.
     * @warning Must not be called from an ISR.
     * @see vTaskSuspend()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/07-vTaskSuspend">FreeRTOS vTaskSuspend documentation</a>
     */
    void suspend() { vTaskSuspend(native_handle); }

    /**
     * @brief Resumes the task.
     * @warning Call only from task context; use resume_from_isr() from an ISR.
     * @see vTaskResume()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/08-vTaskResume">FreeRTOS vTaskResume documentation</a>
     */
    void resume() { vTaskResume(native_handle); }
#endif

#if (INCLUDE_xTaskResumeFromISR == 1) && (INCLUDE_vTaskSuspend == 1)
    /**
     * @brief Resumes a task from an ISR.
     * @warning Call only from an ISR; use resume() from a task context.
     * @note Returns pdTRUE if resuming this task should trigger a context switch, and pdFALSE otherwise
     * @see xTaskResumeFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/09-xTaskResumeFromISR">FreeRTOS xTaskResumeFromISR documentation</a>
     */
    [[nodiscard]] BaseType_t resume_from_isr() { return xTaskResumeFromISR(native_handle); }
#endif

#if (INCLUDE_uxTaskPriorityGet == 1)
    /**
     * @brief Returns the task's current priority.
     * @warning Call only from task context; use get_priority_from_isr() from an ISR.
     * @see uxTaskPriorityGet()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/05-uxTaskPriorityGet">FreeRTOS uxTaskPriorityGet documentation</a>
     */
    [[nodiscard]] UBaseType_t get_priority() const { return uxTaskPriorityGet(native_handle); }

    /**
     * @brief Returns the task's current priority from an ISR.
     * @warning Call only from ISR context; use get_priority() from task context.
     * @see uxTaskPriorityGetFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/11-uxTaskPriorityGetFromISR">FreeRTOS uxTaskPriorityGetFromISR documentation</a>
     */
    [[nodiscard]] UBaseType_t get_priority_from_isr() const { return uxTaskPriorityGetFromISR(native_handle); }
#endif

#if (INCLUDE_vTaskPrioritySet == 1)
    /**
     * @brief Sets the task's priority.
     * @warning Call only from task context.
     * @see vTaskPrioritySet()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/06-vTaskPrioritySet">FreeRTOS vTaskPrioritySet documentation</a>
     */
    void set_priority(const UBaseType_t new_priority) { vTaskPrioritySet(native_handle, new_priority); }
#endif

#if !defined(configUSE_TASK_NOTIFICATIONS) || (configUSE_TASK_NOTIFICATIONS == 1)
    /**
     * @brief Increments one of the task's notification values.
     * @warning Call only from task context; use notify_give_from_isr() from an ISR.
     * @see xTaskNotifyGiveIndexed()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/01-xTaskNotifyGive">FreeRTOS xTaskNotifyGive documentation</a>
     */
    template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
    void notify_give() { static_cast<void>(xTaskNotifyGiveIndexed(native_handle, Index)); }

    /**
     * @brief Increments one of the task's notification values from an ISR.
     * @warning Call only from ISR context; use notify_give() from task context.
     * @see vTaskNotifyGiveIndexedFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/02-vTaskNotifyGiveFromISR">FreeRTOS vTaskNotifyGiveFromISR documentation</a>
     */
    template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
    void notify_give_from_isr(BaseType_t& higher_priority_task_woken) {
        vTaskNotifyGiveIndexedFromISR(native_handle, Index, &higher_priority_task_woken);
    }

    /**
     * @brief Sends a notification to the task.
     * @warning Call only from task context; use notify_from_isr() from an ISR.
     * @see xTaskNotifyIndexed()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/04-xTaskNotify">FreeRTOS xTaskNotify documentation</a>
     */
    template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
    [[nodiscard]] bool notify(const std::uint32_t value, const NotifyAction action) {
        return xTaskNotifyIndexed(native_handle, Index, value, static_cast<eNotifyAction>(action)) == pdPASS;
    }

    /**
     * @brief Sends a notification to the task from an ISR.
     * @warning Call only from ISR context; use notify() from task context.
     * @see xTaskNotifyIndexedFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/07-xTaskNotifyFromISR">FreeRTOS xTaskNotifyFromISR documentation</a>
     */
    template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
    [[nodiscard]] bool notify_from_isr(const std::uint32_t value, const NotifyAction action, BaseType_t& higher_priority_task_woken) {
        return xTaskNotifyIndexedFromISR(native_handle, Index, value, static_cast<eNotifyAction>(action), &higher_priority_task_woken) == pdPASS;
    }

    /**
     * @brief Sends a notification and returns the task's previous notification value.
     * @warning Call only from task context; use notify_and_query_from_isr() from an ISR.
     * @see xTaskNotifyAndQueryIndexed()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/05-xTaskNotifyAndQuery">FreeRTOS xTaskNotifyAndQuery documentation</a>
     */
    template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
    [[nodiscard]] bool notify_and_query(
        const std::uint32_t value, const NotifyAction action, std::uint32_t& previous_notification_value
    ) {
        return xTaskNotifyAndQueryIndexed(native_handle, Index, value, static_cast<eNotifyAction>(action), &previous_notification_value) == pdPASS;
    }

    /**
     * @brief Sends a notification from an ISR and returns the task's previous notification value.
     * @warning Call only from ISR context; use notify_and_query() from task context.
     * @see xTaskNotifyAndQueryIndexedFromISR()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/06-xTaskNotifyAndQueryFromISR">FreeRTOS xTaskNotifyAndQueryFromISR documentation</a>
     */
    template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
    [[nodiscard]] bool notify_and_query_from_isr(
        const std::uint32_t value, const NotifyAction action,
        std::uint32_t& previous_notification_value, BaseType_t& higher_priority_task_woken
    ) {
        return xTaskNotifyAndQueryIndexedFromISR(native_handle, Index, value, static_cast<eNotifyAction>(action), &previous_notification_value, &higher_priority_task_woken) == pdPASS;
    }

    /**
     * @brief Clears a pending notification state on the task.
     * @warning Call only from task context.
     * @see xTaskNotifyStateClearIndexed()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/09-xTaskNotifyStateClear">FreeRTOS xTaskNotifyStateClear documentation</a>
     */
    template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
    [[nodiscard]] bool notify_state_clear() {
        return xTaskNotifyStateClearIndexed(native_handle, Index) == pdTRUE;
    }

    /**
     * @brief Clears bits in one of the task's notification values.
     * @warning Call only from task context.
     * @see ulTaskNotifyValueClearIndexed()
     * @see <a href="https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/10-ulTaskNotifyValueClear">FreeRTOS ulTaskNotifyValueClear documentation</a>
     */
    template <UBaseType_t Index = tskDEFAULT_INDEX_TO_NOTIFY> requires (Index < configTASK_NOTIFICATION_ARRAY_ENTRIES)
    [[nodiscard]] std::uint32_t notify_value_clear(const std::uint32_t bits_to_clear) {
        return ulTaskNotifyValueClearIndexed(native_handle, Index, bits_to_clear);
    }
#endif
};

}  // namespace FreeRTOS

#endif  // RTOS_WRAPPERS_TASK_HPP
