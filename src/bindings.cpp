#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <limits>
#include "robotics_runtime/scheduler.hpp"

namespace py = pybind11;
using namespace robotics;

namespace {
using Row = std::tuple<std::size_t, std::size_t, ns, ns, ns, int, bool>;

std::vector<Job> jobs_for(const std::vector<Row>& rows) {
    std::vector<Job> jobs;
    jobs.reserve(rows.size());
    for (auto [id, index, release, deadline, budget, priority, drop] : rows)
        jobs.push_back({id,index,release,deadline,budget,priority,drop});
    return jobs;
}

py::list trace_for(const std::vector<Event>& events) {
    py::list trace;
    for (const auto& e : events)
        trace.append(py::make_tuple(e.job.task,e.job.index,e.job.release,e.job.deadline,
                                   e.start,e.finish,e.dropped,e.missed(),e.overrun()));
    return trace;
}

struct SimulationClock {
    ns elapsed = 0;
    void reset() { elapsed = 0; }
    ns now() const { return elapsed; }
    void wait_until(ns offset) { elapsed = offset; }
    void advance(ns duration) {
        if (duration < 0 || duration > std::numeric_limits<ns>::max() - elapsed)
            throw std::invalid_argument("Invalid simulated duration");
        elapsed += duration;
    }
};
} // namespace

PYBIND11_MODULE(_native, m) {
    m.def("execute", [](const std::vector<Row>& rows, bool fixed, py::function callback, ns spin_ns) {
        auto jobs = jobs_for(rows);
        Clock timer;
        timer.spin_ns = spin_ns;
        std::vector<Event> events;
        {
            py::gil_scoped_release unlock;
            events = dispatch(std::move(jobs), fixed ? Policy::fixed : Policy::edf,
                              timer, [&](const Job& job) {
                py::gil_scoped_acquire lock;
                callback(job.task, job.index);
            });
        }
        return trace_for(events);
    }, py::arg("rows"), py::arg("fixed"), py::arg("callback"), py::arg("spin_ns") = 0);

    m.def("simulate", [](const std::vector<Row>& rows, bool fixed,
                         const std::vector<std::vector<ns>>& durations) {
        SimulationClock timer;
        return trace_for(dispatch(jobs_for(rows), fixed ? Policy::fixed : Policy::edf,
                                  timer, [&](const Job& job) {
            timer.advance(durations.at(job.task).at(job.index));
        }));
    });
}
