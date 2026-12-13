#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include "robotics_runtime/scheduler.hpp"

namespace py = pybind11;
using namespace robotics;

PYBIND11_MODULE(_native, m) {
    using Row = std::tuple<std::size_t, std::size_t, ns, ns, ns, int, bool>;
    m.def("execute", [](const std::vector<Row>& rows, bool fixed, py::function callback) {
        std::vector<Job> jobs;
        jobs.reserve(rows.size());
        for (auto [id, index, release, deadline, budget, priority, drop] : rows)
            jobs.push_back({id,index,release,deadline,budget,priority,drop});
        Clock timer;
        std::vector<Event> events;
        {
            py::gil_scoped_release unlock;
            events = dispatch(std::move(jobs), fixed ? Policy::fixed : Policy::edf,
                              timer, [&](const Job& job) {
                py::gil_scoped_acquire lock;
                callback(job.task, job.index);
            });
        }
        py::list trace;
        for (const auto& e : events)
            trace.append(py::make_tuple(e.job.task,e.job.index,e.job.release,e.job.deadline,
                                       e.start,e.finish,e.dropped,e.missed(),e.overrun()));
        return trace;
    });
}
