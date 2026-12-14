#ifdef NDEBUG
#undef NDEBUG
#endif
#include "robotics_runtime/scheduler.hpp"
#include <cassert>
using namespace robotics;
struct Fake {
    ns t = 0;
    void reset() { t=0; }
    ns now() { return t; }
    void wait_until(ns n) { t=n; }
};
int main() {
    Fake clock;
    const std::vector<Job> jobs{{0,0,0,10,5,9},{1,0,0,4,3,1},{2,0,1,6,1,2,true},{0,1,20,30,0}};
    auto work = [&](Job){clock.t+=4;};
    auto trace=dispatch(jobs,Policy::fixed,clock,work);
    assert(trace.size()==4 && trace[0].job.task==0 && trace[1].job.task==2);
    assert(trace[2].missed() && trace[3].start==20);
    auto edf=dispatch(jobs,Policy::edf,clock,[&](Job){clock.t+=7;});
    assert(edf[0].job.task==1 && edf[0].overrun() && edf[1].dropped);
    assert(edf[1].finish==7 && edf[2].start==7 && edf[3].start==20);
    assert(edf[0].response_ns()==7 && !edf[1].response_ns());
    assert(edf[1].missed() && edf[2].response_ns()==14 && edf[3].response_ns()==7);
    Clock bounded;
    assert(bounded.spin_ns == 0);
    bounded.spin_ns = 250'000;
    bounded.reset();
    bounded.wait_until(1'000'000);
    assert(bounded.now() >= 1'000'000);
    for (auto invalid : {-1, 1'000'001}) {
        bounded.spin_ns = invalid;
        try {
            bounded.reset();
            assert(false);
        } catch (const std::invalid_argument&) {}
    }
    std::stop_source stop;
    assert(dispatch(jobs,Policy::edf,clock,[&](Job){stop.request_stop();},stop.get_token()).size()==1);
}
