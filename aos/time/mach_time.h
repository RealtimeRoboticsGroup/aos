#ifndef AOS_TIME_MACH_TIME_H_
#define AOS_TIME_MACH_TIME_H_

#include <chrono>
#include <cstdint>

// Conversions between mach_absolute_time() ticks and nanoseconds, which differ
// on Apple silicon.  macOS only.

namespace aos::time {

// Rounds down.  Saturates at nanoseconds::max() rather than wrapping.
std::chrono::nanoseconds MachTicksToDuration(uint64_t ticks);

// Rounds up, so a deadline converted to ticks is never early.  Saturates
// rather than wrapping, and a negative duration is 0 ticks, so a deadline
// before the epoch is already due.
uint64_t DurationToMachTicks(std::chrono::nanoseconds duration);

}  // namespace aos::time

#endif  // AOS_TIME_MACH_TIME_H_
