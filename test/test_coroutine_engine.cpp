/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The local coroutine engine (src/abstractx_engine/coroutine_task.hpp):
 *  1. pool: a full pool gives nullptr, never memory that is still in use; a freed block is reused
 *  2. pool: tasks created past the pool's capacity do not run and do not damage live frames
 *  3. pool: 100000 short tasks do not touch a frame that stays live
 *  4. sleep: the code after co_await sleep_ms() does not run before the time has passed
 *  5. child: co_await of a child that is still waiting does not return; the parent gets the
 *     child's value, not T{}
 *  6. child: three levels of children that never wait finish in one resume()
 *  7. when_all / when_any inside a coroutine wait for their members
 */
#undef NDEBUG
#include "coroutine_task.hpp"

#include <array>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

using namespace abstractx;
using Pool = CoroutineStaticPool<16384>;

namespace {

uint64_t now_ms() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

// A frame of about 2 kB that checks its own content after every suspension.
Task<int> big_frame_task(uint8_t id, int* corrupt) {
    std::array<uint8_t, 2000> pad{};
    pad.fill(id);
    for (int round = 0; round < 3; ++round) {
        co_await std::suspend_always{};
        for (const uint8_t b : pad) {
            if (b != id) ++*corrupt;
        }
    }
    co_return static_cast<int>(id);
}

Task<int> quick_task(int v) { co_return v * 2; }

Task<void> sleeper(uint32_t ms, bool* after) {
    co_await sleep_ms(ms);
    *after = true;
}

Task<int> slow_child(uint32_t ms) {
    co_await sleep_ms(ms);
    co_return 7;
}

Task<int> parent_of_slow_child(uint32_t ms, bool* got) {
    const int v = co_await slow_child(ms);
    *got = true;
    co_return v + 100;
}

Task<int> level3() { co_return 3; }
Task<int> level2() { co_return 20 + co_await level3(); }
Task<int> level1() { co_return 100 + co_await level2(); }

Task<int> join_two(uint32_t ms_a, uint32_t ms_b) {
    Task<int> a = slow_child(ms_a);
    Task<int> b = slow_child(ms_b);
    co_await when_all(a, b);
    co_return a.value() + b.value();
}

Task<int> race_two(uint32_t ms_task, uint32_t ms_timeout) {
    Task<int> a = slow_child(ms_task);
    const size_t winner = co_await when_any(a, sleep_ms(ms_timeout));
    co_return static_cast<int>(winner);
}

} // namespace

// An argument runs one numbered case alone.
int main(int argc, char** argv) {
    const int only = (argc > 1) ? std::atoi(argv[1]) : 0;
    if (only == 0 || only == 1) {   // 1
        void* blk[4]{};
        for (auto& b : blk) {
            b = Pool::allocate(4096u);
            assert(b != nullptr);
        }
        for (int i = 0; i < 4; ++i)
            for (int j = i + 1; j < 4; ++j) assert(blk[i] != blk[j]);
        assert(Pool::allocate(64u) == nullptr && "a full pool gives nullptr, not a block in use");
        Pool::deallocate(blk[2]);
        void* again = Pool::allocate(4096u);
        assert(again == blk[2] && "the freed block is reused");
        for (auto* b : blk) Pool::deallocate(b);
        void* whole = Pool::allocate(16384u);
        assert(whole != nullptr && "after freeing all, the whole pool is one block again");
        Pool::deallocate(whole);
        assert(Pool::allocate(16385u) == nullptr);
        std::puts("[+] 1 pool: full gives nullptr, freed blocks are reused");
    }
    if (only == 0 || only == 2) {   // 2
        int corrupt = 0;
        std::array<Task<int>, 12> tasks{
            big_frame_task(1, &corrupt), big_frame_task(2, &corrupt), big_frame_task(3, &corrupt),
            big_frame_task(4, &corrupt), big_frame_task(5, &corrupt), big_frame_task(6, &corrupt),
            big_frame_task(7, &corrupt), big_frame_task(8, &corrupt), big_frame_task(9, &corrupt),
            big_frame_task(10, &corrupt), big_frame_task(11, &corrupt), big_frame_task(12, &corrupt)};
        int live = 0;
        for (auto& t : tasks) {
            if (!t.done()) ++live;   // a task that got no frame is done() from the start
        }
        assert(live >= 4 && live < 12 && "12 frames of 2 kB do not fit in 16 kB: some are refused");
        for (int round = 0; round < 5; ++round)
            for (auto& t : tasks) (void)t.resume();
        assert(corrupt == 0 && "no live frame was overwritten");
        int finished = 0;
        for (size_t i = 0; i < tasks.size(); ++i) {
            if (tasks[i].value() == static_cast<int>(i + 1)) ++finished;
            else assert(tasks[i].value() == 0 && "a refused task gives T{}");
        }
        assert(finished == live);
        std::printf("[+] 2 pool: %d of 12 big tasks ran, the rest were refused, no frame damaged\n", live);
    }
    if (only == 0 || only == 3) {   // 3
        int corrupt = 0;
        Task<int> keeper = big_frame_task(42, &corrupt);
        (void)keeper.resume();
        for (int i = 0; i < 100000; ++i) {
            Task<int> q = quick_task(i);
            (void)q.resume();
            assert(q.done() && q.value() == i * 2);
        }
        while (keeper.resume()) {}
        assert(corrupt == 0 && keeper.value() == 42 && "the live frame survives 100000 allocations");
        std::puts("[+] 3 pool: 100000 short tasks, the live frame is intact");
    }
    if (only == 0 || only == 4) {   // 4
        bool after = false;
        Task<void> t = sleeper(60u, &after);
        const uint64_t t0 = now_ms();
        for (int i = 0; i < 5; ++i) (void)t.resume();
        if (now_ms() - t0 < 50u) assert(!after && !t.done() && "five resumes do not end a 60 ms sleep");
        while (t.resume()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        assert(after && now_ms() - t0 >= 60u && "the sleep lasted at least its time");
        std::puts("[+] 4 sleep_ms waits for the time, not for the next resume");
    }
    if (only == 0 || only == 5) {   // 5
        bool got = false;
        Task<int> p = parent_of_slow_child(60u, &got);
        const uint64_t t0 = now_ms();
        for (int i = 0; i < 5; ++i) (void)p.resume();
        if (now_ms() - t0 < 50u) assert(!got && !p.done() && "the parent waits for its child");
        while (p.resume()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        assert(got && p.value() == 107 && "the parent gets the child's value");
        assert(now_ms() - t0 >= 60u);
        std::puts("[+] 5 co_await child waits and returns the child's value");
    }
    if (only == 0 || only == 6) {   // 6
        Task<int> t = level1();
        (void)t.resume();
        assert(t.done() && t.value() == 123);
        std::puts("[+] 6 children that never wait finish in one resume");
    }
    if (only == 0 || only == 7) {   // 7
        Task<int> j = join_two(20u, 40u);
        const uint64_t t0 = now_ms();
        (void)j.resume();
        (void)j.resume();
        if (now_ms() - t0 < 15u) assert(!j.done());
        while (j.resume()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        assert(j.value() == 14 && now_ms() - t0 >= 40u && "when_all waits for both");

        Task<int> task_wins = race_two(10u, 2000u);
        while (task_wins.resume()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        assert(task_wins.value() == 0);
        Task<int> timer_wins = race_two(2000u, 10u);
        const uint64_t t1 = now_ms();
        while (timer_wins.resume()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        assert(timer_wins.value() == 1 && now_ms() - t1 < 1500u);
        std::puts("[+] 7 when_all and when_any wait inside a coroutine");
    }
    assert(Pool::used_bytes() == 0u && "every frame was given back");
    std::puts("test_coroutine_engine: PASS");
    return 0;
}
