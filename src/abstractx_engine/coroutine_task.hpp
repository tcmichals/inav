/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `inav-abstractx` - Zero-Allocation C++20 Coroutine Task Engine, Awaiters & Parallel Combinators
 *
 * Standards: MISRA C++:2023, DO-178C Avionics, NASA Power of 10
 *
 * Features:
 * 1. Zero-Allocation Static Memory Pool for coroutine frame management: frames are freed and
 *    reused, and a full pool is reported (Task::valid() false), never handed out twice.
 * 2. Value-returning and void Task<T> abstractions with compile-time lifecycle safety.
 * 3. Microsecond-accurate non-blocking TimerAwaiter (sleep_us / sleep_ms).
 * 4. Parallel Combinator '&&' (when_all): Synchronous multi-sensor join.
 * 5. Parallel Combinator '||' (when_any): Race condition, watchdog timer, and failsafe detection.
 */

#ifndef COROUTINE_TASK_HPP
#define COROUTINE_TASK_HPP

#include <coroutine>
#include <cstdint>
#include <cstddef>
#include <utility>
#include <optional>
#include <tuple>
#include <chrono>
#include <concepts>

namespace abstractx {

// =============================================================================
// 1. Zero-Allocation Coroutine Static Memory Pool (first fit over 64-byte units)
// =============================================================================
// A frame takes a run of whole 64-byte units and gives them back when it is destroyed. When no run
// is long enough allocate() returns nullptr; it never hands out memory that a live frame holds.
// One execution context only (no lock): every task of a pool is created, resumed and destroyed on
// the same thread or core, as before.
template <size_t PoolSize = 65536>
class CoroutineStaticPool {
public:
    static constexpr size_t kUnit = 64u;
    static constexpr size_t kUnits = PoolSize / kUnit;
    static_assert(PoolSize % kUnit == 0u && kUnits > 0u && kUnits <= 65535u);

    [[nodiscard]] static void* allocate(size_t size) noexcept {
        const size_t need = (size + (kUnit - 1u)) / kUnit;
        if (need == 0u || need > kUnits) {
            ++failed_;
            return nullptr;
        }
        size_t run_start = 0u;
        size_t run_len = 0u;
        size_t i = 0u;
        for (size_t guard = 0u; guard < kUnits && i < kUnits; ++guard) {
            if (run_[i] != 0u) {           // head of a live frame: skip it
                i += run_[i];
                run_len = 0u;
                run_start = i;
                continue;
            }
            ++run_len;
            ++i;
            if (run_len == need) {
                run_[run_start] = static_cast<uint16_t>(need);
                used_units_ += need;
                if (used_units_ > high_water_units_) high_water_units_ = used_units_;
                return &pool_[run_start * kUnit];
            }
        }
        ++failed_;
        return nullptr;
    }

    // A pointer that allocate() did not return, or that was already freed, changes nothing.
    static void deallocate(void* ptr) noexcept {
        if (ptr == nullptr) return;
        const auto* p = static_cast<const uint8_t*>(ptr);
        if (p < &pool_[0] || p >= &pool_[0] + PoolSize) return;
        const auto offset = static_cast<size_t>(p - &pool_[0]);
        if (offset % kUnit != 0u) return;
        const size_t idx = offset / kUnit;
        used_units_ -= run_[idx];
        run_[idx] = 0u;
    }

    // Empties the pool. Refused (returns false) while a frame is live.
    static bool reset() noexcept {
        if (used_units_ != 0u) return false;
        high_water_units_ = 0u;
        failed_ = 0u;
        return true;
    }

    [[nodiscard]] static size_t used_bytes() noexcept { return used_units_ * kUnit; }
    [[nodiscard]] static size_t high_water_bytes() noexcept { return high_water_units_ * kUnit; }
    [[nodiscard]] static uint32_t failed_allocations() noexcept { return failed_; }

private:
    alignas(64) static inline uint8_t pool_[PoolSize];
    static inline uint16_t run_[kUnits]{};   // units held by the frame that starts here, else 0
    static inline size_t used_units_{0};
    static inline size_t high_water_units_{0};
    static inline uint32_t failed_{0};
};

// =============================================================================
// 2. C++20 Zero-Allocation Coroutine Task<T>
// =============================================================================
// A top-level task is pumped with resume(). A task waits in one of three ways, and resume() resumes
// a coroutine only when its wait is over:
//   - on a child task (co_await child): the child runs first; the parent continues when the child
//     has returned, and gets the child's value
//   - on a condition (timer, sample awaiters, when_all, when_any): polled at each resume()
//   - a plain suspension (std::suspend_always, YieldTick): until the next resume()
namespace engine_detail {

struct PromiseBase {
    std::coroutine_handle<> self_{};
    PromiseBase* child_{nullptr};
    bool (*poll_)(void*) noexcept {nullptr};
    void* poll_ctx_{nullptr};
    bool started_{false};

    void wait_until(bool (*poll)(void*) noexcept, void* ctx) noexcept {
        poll_ = poll;
        poll_ctx_ = ctx;
    }
};

inline constexpr uint32_t kMaxAwaitDepth = 16u;      // co_await child nesting
inline constexpr uint32_t kMaxStepsPerResume = 256u; // coroutine resumes in one Task::resume()

// Runs the chain under root until it waits again. Both loops are bounded; when a bound is reached
// the chain is left as it is and the next resume() goes on.
inline void drive(PromiseBase& root) noexcept {
    bool resumed_in_this_call = false;
    for (uint32_t step = 0u; step < kMaxStepsPerResume; ++step) {
        PromiseBase* parent = nullptr;
        PromiseBase* leaf = &root;
        for (uint32_t depth = 0u; depth < kMaxAwaitDepth && leaf->child_ != nullptr; ++depth) {
            parent = leaf;
            leaf = leaf->child_;
        }
        if (leaf->child_ != nullptr) return;         // deeper than kMaxAwaitDepth: do not resume
        if (leaf->self_.done()) {
            if (parent == nullptr) return;           // the top-level task has returned
            parent->child_ = nullptr;                // child returned: its parent takes the value
            parent->self_.resume();
            resumed_in_this_call = true;
            continue;
        }
        if (leaf->poll_ != nullptr) {
            if (!leaf->poll_(leaf->poll_ctx_)) return;   // still waiting
            leaf->poll_ = nullptr;
        } else if (leaf->started_ && resumed_in_this_call) {
            return;                                  // plain suspension made in this call
        }
        leaf->started_ = true;
        leaf->self_.resume();
        resumed_in_this_call = true;
    }
}

template <typename P>
concept EnginePromise = std::derived_from<P, PromiseBase>;

} // namespace engine_detail

template <typename T = void>
class Task {
public:
    struct promise_type : engine_detail::PromiseBase {
        std::optional<T> result_{std::nullopt};

        Task get_return_object() noexcept {
            auto h = std::coroutine_handle<promise_type>::from_promise(*this);
            self_ = h;
            return Task{h};
        }
        static Task get_return_object_on_allocation_failure() noexcept {
            return Task{nullptr};
        }
        std::suspend_always initial_suspend() noexcept { return {}; }
        std::suspend_always final_suspend() noexcept { return {}; }

        void unhandled_exception() noexcept {}
        void return_value(T val) noexcept { result_ = std::move(val); }

        static void* operator new(size_t size) noexcept {
            return CoroutineStaticPool<16384>::allocate(size);
        }
        static void operator delete(void* ptr) noexcept {
            CoroutineStaticPool<16384>::deallocate(ptr);
        }
    };

    explicit Task(std::coroutine_handle<promise_type> handle) noexcept : handle_(handle) {}
    ~Task() noexcept {
        if (handle_) handle_.destroy();
    }

    Task(const Task&) = delete;
    Task& operator=(const Task&) = delete;

    Task(Task&& other) noexcept : handle_(other.handle_) {
        other.handle_ = nullptr;
    }
    Task& operator=(Task&& other) noexcept {
        if (this != &other) {
            if (handle_) handle_.destroy();
            handle_ = other.handle_;
            other.handle_ = nullptr;
        }
        return *this;
    }

    // False when the frame pool had no room (or the task was moved from): such a task is done(),
    // never runs, and gives T{}.
    [[nodiscard]] bool valid() const noexcept { return static_cast<bool>(handle_); }

    [[nodiscard]] bool done() const noexcept {
        return !handle_ || handle_.done();
    }

    bool resume() noexcept {
        if (handle_ && !handle_.done()) {
            engine_detail::drive(handle_.promise());
            return !handle_.done();
        }
        return false;
    }

    [[nodiscard]] T value() const noexcept {
        return handle_ ? handle_.promise().result_.value_or(T{}) : T{};
    }

    [[nodiscard]] bool await_ready() const noexcept {
        return !handle_ || handle_.done();
    }

    template <engine_detail::EnginePromise P>
    void await_suspend(std::coroutine_handle<P> parent) noexcept {
        parent.promise().child_ = &handle_.promise();
    }

    [[nodiscard]] T await_resume() const noexcept {
        return value();
    }

private:
    std::coroutine_handle<promise_type> handle_{nullptr};
};

template <>
class Task<void> {
public:
    struct promise_type : engine_detail::PromiseBase {
        Task get_return_object() noexcept {
            auto h = std::coroutine_handle<promise_type>::from_promise(*this);
            self_ = h;
            return Task{h};
        }
        static Task get_return_object_on_allocation_failure() noexcept {
            return Task{nullptr};
        }
        std::suspend_always initial_suspend() noexcept { return {}; }
        std::suspend_always final_suspend() noexcept { return {}; }

        void unhandled_exception() noexcept {}
        void return_void() noexcept {}

        static void* operator new(size_t size) noexcept {
            return CoroutineStaticPool<16384>::allocate(size);
        }
        static void operator delete(void* ptr) noexcept {
            CoroutineStaticPool<16384>::deallocate(ptr);
        }
    };

    explicit Task(std::coroutine_handle<promise_type> handle) noexcept : handle_(handle) {}
    ~Task() noexcept {
        if (handle_) handle_.destroy();
    }

    Task(const Task&) = delete;
    Task& operator=(const Task&) = delete;

    Task(Task&& other) noexcept : handle_(other.handle_) {
        other.handle_ = nullptr;
    }
    Task& operator=(Task&& other) noexcept {
        if (this != &other) {
            if (handle_) handle_.destroy();
            handle_ = other.handle_;
            other.handle_ = nullptr;
        }
        return *this;
    }

    // False when the frame pool had no room (or the task was moved from): such a task is done()
    // and never runs.
    [[nodiscard]] bool valid() const noexcept { return static_cast<bool>(handle_); }

    [[nodiscard]] bool done() const noexcept {
        return !handle_ || handle_.done();
    }

    bool resume() noexcept {
        if (handle_ && !handle_.done()) {
            engine_detail::drive(handle_.promise());
            return !handle_.done();
        }
        return false;
    }

    [[nodiscard]] bool await_ready() const noexcept {
        return !handle_ || handle_.done();
    }

    template <engine_detail::EnginePromise P>
    void await_suspend(std::coroutine_handle<P> parent) noexcept {
        parent.promise().child_ = &handle_.promise();
    }

    void await_resume() const noexcept {}

private:
    std::coroutine_handle<promise_type> handle_{nullptr};
};

// =============================================================================
// 3. Custom Awaiters & Timeouts
// =============================================================================

// C++20 Custom Awaiter: Yield control for one tick
struct YieldTick {
    [[nodiscard]] constexpr bool await_ready() const noexcept { return false; }
    constexpr void await_suspend(std::coroutine_handle<>) const noexcept {}
    constexpr void await_resume() const noexcept {}
    [[nodiscard]] constexpr bool done() const noexcept { return true; }
    constexpr void resume() const noexcept {}
};

// C++20 Custom Awaiter: Microsecond-Accurate Non-Blocking Coroutine Timer
// The coroutine is resumed when the deadline has passed (or the timer was cancelled), however
// often its task is pumped before that.
struct TimerAwaiter {
    uint64_t deadline_us_{0};
    bool cancelled_{false};

    explicit TimerAwaiter(uint32_t delay_us) noexcept
        : deadline_us_(now_us() + static_cast<uint64_t>(delay_us)) {}

    [[nodiscard]] bool await_ready() const noexcept {
        return cancelled_ || (now_us() >= deadline_us_);
    }

    template <engine_detail::EnginePromise P>
    void await_suspend(std::coroutine_handle<P> h) noexcept {
        h.promise().wait_until(
            [](void* self) noexcept { return static_cast<const TimerAwaiter*>(self)->await_ready(); }, this);
    }

    bool await_resume() const noexcept {
        return !cancelled_;
    }

    void cancel() noexcept {
        cancelled_ = true;
    }

    [[nodiscard]] bool done() const noexcept {
        return await_ready();
    }

    constexpr void resume() const noexcept {}

private:
    static uint64_t now_us() noexcept {
        auto now = std::chrono::steady_clock::now().time_since_epoch();
        return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now).count());
    }
};

[[nodiscard]] inline TimerAwaiter sleep_us(uint32_t us) noexcept { return TimerAwaiter(us); }
[[nodiscard]] inline TimerAwaiter sleep_ms(uint32_t ms) noexcept { return TimerAwaiter(ms * 1000); }

// C++20 Custom Awaiter: IMU Burst Telemetry Awaiter (waits until the ring gives a sample)
template <typename RingType>
struct ImuSampleAwaiter {
    RingType& ring;
    typename RingType::value_type result{};

    bool await_ready() noexcept {
        if (!ring.empty()) {
            auto opt = ring.pop();
            if (opt.has_value()) {
                result = opt.value();
                return true;
            }
        }
        return false;
    }

    template <engine_detail::EnginePromise P>
    void await_suspend(std::coroutine_handle<P> h) noexcept {
        h.promise().wait_until(
            [](void* self) noexcept { return static_cast<ImuSampleAwaiter*>(self)->await_ready(); }, this);
    }

    typename RingType::value_type await_resume() noexcept {
        return result;
    }

    [[nodiscard]] constexpr bool done() const noexcept { return true; }
    constexpr void resume() const noexcept {}
};

// C++20 Custom Awaiter: Barometer Sensor Telemetry Awaiter
template <typename BaroDriverType, typename TlpType>
struct BaroSampleAwaiter {
    const TlpType& tlp;
    bool ready{false};

    bool await_ready() noexcept {
        return ready;
    }

    template <engine_detail::EnginePromise P>
    void await_suspend(std::coroutine_handle<P> h) noexcept {
        h.promise().wait_until(
            [](void* self) noexcept { return static_cast<const BaroSampleAwaiter*>(self)->ready; }, this);
    }

    auto await_resume() noexcept {
        return BaroDriverType::parse_tlp(tlp);
    }

    [[nodiscard]] constexpr bool done() const noexcept { return ready; }
    constexpr void resume() const noexcept {}
};

// C++20 Custom Awaiter: GPS Sensor Telemetry Awaiter
template <typename GpsDriverType>
struct GpsSampleAwaiter {
    const GpsDriverType& driver;

    bool await_ready() noexcept {
        return driver.latest_sample().valid;
    }

    template <engine_detail::EnginePromise P>
    void await_suspend(std::coroutine_handle<P> h) noexcept {
        h.promise().wait_until(
            [](void* self) noexcept { return static_cast<const GpsSampleAwaiter*>(self)->done(); }, this);
    }

    auto await_resume() noexcept {
        return driver.latest_sample();
    }

    [[nodiscard]] bool done() const noexcept { return driver.latest_sample().valid; }
    constexpr void resume() const noexcept {}
};



// =============================================================================
// 4. Parallel Combinators: '&&' (when_all) and '||' (when_any)
// =============================================================================

// C++20 Zero-Allocation Multi-Task Parallel Combinator: WhenAll (&& Join)
// co_await when_all(...) returns when every member is done; each pump of the awaiting task steps
// the members that are not done.
template <typename... Tasks>
struct WhenAllAwaiter {
    std::tuple<Tasks...> tasks;

    constexpr explicit WhenAllAwaiter(Tasks&&... t) noexcept : tasks(std::forward<Tasks>(t)...) {}

    bool await_ready() noexcept {
        std::apply([](auto&... t) {
            auto step_one = [](auto& task) {
                if constexpr (requires { task.resume(); }) {
                    if (!task.done()) {
                        task.resume();
                    }
                }
            };
            (step_one(t), ...);
        }, tasks);

        return std::apply([](auto&... t) {
            return (t.done() && ...);
        }, tasks);
    }

    template <engine_detail::EnginePromise P>
    void await_suspend(std::coroutine_handle<P> h) noexcept {
        h.promise().wait_until(
            [](void* self) noexcept { return static_cast<WhenAllAwaiter*>(self)->await_ready(); }, this);
    }
    constexpr void await_resume() const noexcept {}
};

template <typename... Tasks>
[[nodiscard]] constexpr auto when_all(Tasks&&... tasks) noexcept {
    return WhenAllAwaiter<Tasks...>{std::forward<Tasks>(tasks)...};
}

// C++20 Zero-Allocation Multi-Task Parallel Combinator: WhenAny (|| Race)
// await_ready() only looks at the members. co_await when_any(...) returns when one member is done;
// each pump of the awaiting task steps the members that are not done.
template <typename... Tasks>
struct WhenAnyAwaiter {
    std::tuple<Tasks...> tasks;
    size_t winner_index{0};

    constexpr explicit WhenAnyAwaiter(Tasks&&... t) noexcept : tasks(std::forward<Tasks>(t)...) {}

    bool await_ready() noexcept {
        size_t idx = 0;
        bool any_done = false;

        std::apply([&](auto&... t) {
            auto check_one = [&](auto& task) {
                if (task.done() && !any_done) {
                    winner_index = idx;
                    any_done = true;
                }
                ++idx;
            };
            (check_one(t), ...);
        }, tasks);

        if (any_done) {
            // Automatically cancel losing cancellable awaitables
            size_t c_idx = 0;
            std::apply([&](auto&... t) {
                auto cancel_if_other = [&](auto& task) {
                    if (c_idx != winner_index) {
                        if constexpr (requires { task.cancel(); }) {
                            task.cancel();
                        }
                    }
                    ++c_idx;
                };
                (cancel_if_other(t), ...);
            }, tasks);
        }

        return any_done;
    }

    bool step_and_check() noexcept {
        if (await_ready()) return true;
        std::apply([](auto&... t) {
            auto step_one = [](auto& task) {
                if constexpr (requires { task.resume(); }) {
                    if (!task.done()) {
                        task.resume();
                    }
                }
            };
            (step_one(t), ...);
        }, tasks);
        return await_ready();
    }

    template <engine_detail::EnginePromise P>
    void await_suspend(std::coroutine_handle<P> h) noexcept {
        h.promise().wait_until(
            [](void* self) noexcept { return static_cast<WhenAnyAwaiter*>(self)->step_and_check(); }, this);
    }
    [[nodiscard]] constexpr size_t await_resume() const noexcept { return winner_index; }
};


template <typename... Tasks>
[[nodiscard]] constexpr auto when_any(Tasks&&... tasks) noexcept {
    return WhenAnyAwaiter<Tasks...>{std::forward<Tasks>(tasks)...};
}


} // namespace abstractx

#endif // COROUTINE_TASK_HPP
