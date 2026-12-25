#pragma once

#include <pthread.h>
#include <sched.h>

namespace dai {
namespace gate {

class RealTimePriority {  // the lowest one, for the calling thread and the threads that it creates
   public:
    RealTimePriority() {
        sched_param realTime{};
        realTime.sched_priority = sched_get_priority_min(SCHED_RR);
        changed = pthread_getschedparam(pthread_self(), &policy, &param) == 0 && pthread_setschedparam(pthread_self(), SCHED_RR, &realTime) == 0;
    }
    ~RealTimePriority() {
        if(changed) pthread_setschedparam(pthread_self(), policy, &param);
    }
    RealTimePriority(const RealTimePriority&) = delete;
    RealTimePriority& operator=(const RealTimePriority&) = delete;

   private:
    int policy = SCHED_OTHER;
    sched_param param{};
    bool changed = false;
};

}  // namespace gate
}  // namespace dai
