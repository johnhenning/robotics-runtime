#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <stop_token>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <vector>

namespace robotics {
using ns = std::int64_t;
enum class Policy { edf, fixed };
struct Job {
    std::size_t task, index;
    ns release, deadline, budget;  // absolute offsets from epoch, zero budget disables check
    int priority = 0;
    bool drop_expired = false;
};
struct Event {
    Job job;
    ns start, finish;
    bool dropped;
    // A dropped job has no callback completion.
    std::optional<ns> response_ns() const {
        if (dropped) return std::nullopt;
        return finish - job.release;
    }
    bool missed() const { return dropped || finish >= job.deadline; }
    bool overrun() const { return job.budget && !dropped && finish-start > job.budget; }
};

struct Clock {
    using Steady = std::chrono::steady_clock;
    Steady::time_point origin;
    ns spin_ns = 0;
    void reset() {
        if (spin_ns < 0 || spin_ns > 1'000'000)
            throw std::invalid_argument("spin_ns must be between 0 and 1000000");
        origin = Steady::now();
    }
    ns now() const {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now()-origin).count();
    }
    void wait_until(ns offset) const {
        const auto target = origin + std::chrono::nanoseconds(offset);
        if (!spin_ns) {
            std::this_thread::sleep_until(target);
            return;
        }
        // Recheck after shorter sleeps so a coalesced wake need not miss
        // the entire release. Spin only within the final requested window.
        const auto window = std::chrono::nanoseconds(spin_ns);
        for (;;) {
            const auto now = Steady::now();
            if (now >= target) return;
            const auto remaining = target - now;
            if (remaining > window)
                std::this_thread::sleep_until(now + remaining / 2);
        }
    }
};

// One bounded, non-preemptive lane per invocation. All scheduler storage
// is reserved before the first release. A stopped lane returns a trace prefix.
template<class Timer, class Callback>
std::vector<Event> dispatch(std::vector<Job> jobs, Policy policy, Timer& clock,
                            Callback&& invoke, std::stop_token stop = {}) {
    for (const auto& j : jobs) {
        if (j.release < 0 || j.deadline <= j.release || j.budget < 0 ||
            j.budget > j.deadline-j.release)
            throw std::invalid_argument("invalid release, deadline or budget");
    }
    std::stable_sort(jobs.begin(), jobs.end(), [](auto& a, auto& b){
        return a.release < b.release;
    });
    auto later = [&](std::size_t i, std::size_t k) {
        const auto& a = jobs[i];
        const auto& b = jobs[k];
        if (policy == Policy::fixed && a.priority != b.priority)
            return a.priority < b.priority;
        return std::tie(a.deadline, i) > std::tie(b.deadline, k);
    };
    std::vector<std::size_t> ready;
    std::vector<Event> events;
    ready.reserve(jobs.size());
    events.reserve(jobs.size());
    std::size_t next = 0;
    clock.reset();
    while ((next < jobs.size() || !ready.empty()) && !stop.stop_requested()) {
        const ns now = clock.now();
        while (next < jobs.size() && jobs[next].release <= now) {
            ready.push_back(next++);
            std::push_heap(ready.begin(), ready.end(), later);
        }
        if (ready.empty()) {
            const ns delay = jobs[next].release - now;
            clock.wait_until(now + std::min<ns>(delay, 50'000'000));
            continue;
        }
        std::pop_heap(ready.begin(), ready.end(), later);
        const Job job = jobs[ready.back()];
        ready.pop_back();
        const ns start = clock.now();
        const bool drop = job.drop_expired && start >= job.deadline;
        if (!drop) invoke(job);
        events.push_back({job, start, clock.now(), drop});
    }
    return events;
}
} // namespace robotics
