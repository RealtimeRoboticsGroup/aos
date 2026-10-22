#include "aos/util/proc_stat.h"

#include <libproc.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/numeric/int128.h"

#include "aos/time/mach_time.h"

namespace aos::util {
namespace {

// Linux reports times in clock ticks, so convert to the same.
int64_t ClockTicksPerSecond() {
  static const int64_t ticks = []() {
    const int64_t result = sysconf(_SC_CLK_TCK);
    ABSL_PCHECK(result > 0) << ": Failed to read the clock tick rate";
    return result;
  }();
  return ticks;
}

int64_t PageSize() {
  static const int64_t page_size = []() {
    const int64_t result = sysconf(_SC_PAGESIZE);
    ABSL_PCHECK(result > 0) << ": Failed to read the page size";
    return result;
  }();
  return page_size;
}

// libproc reports task CPU times in mach_absolute_time() ticks.
uint64_t MachTimeToClockTicks(uint64_t mach_time) {
  return static_cast<uint64_t>(
      absl::int128(time::MachTicksToDuration(mach_time).count()) *
      ClockTicksPerSecond() / 1000000000);
}

// Microseconds since the epoch at which the system booted.
int64_t BootTimeMicroseconds() {
  static const int64_t boot_time = []() {
    struct timeval boot_time;
    size_t size = sizeof(boot_time);
    ABSL_PCHECK(sysctlbyname("kern.boottime", &boot_time, &size, nullptr, 0) ==
                0);
    return static_cast<int64_t>(boot_time.tv_sec) * 1000000 + boot_time.tv_usec;
  }();
  return boot_time;
}

char StatusToState(uint32_t status) {
  switch (status) {
    case SSLEEP:
      return 'S';
    case SSTOP:
      return 'T';
    case SZOMB:
      return 'Z';
    case SIDL:
    case SRUN:
    default:
      return 'R';
  }
}

}  // namespace

std::optional<ProcStat> ReadProcStat(const pid_t pid,
                                     const std::optional<pid_t> tid) {
  if (tid.has_value()) {
    return std::nullopt;
  }

  struct proc_taskallinfo info;
  const int size =
      proc_pidinfo(pid, PROC_PIDTASKALLINFO, 0, &info, sizeof(info));
  if (size != static_cast<int>(sizeof(info))) {
    ABSL_VLOG(1) << "Can't read process info for " << pid;
    return std::nullopt;
  }

  // pbi_name is the longer name, but isn't always filled in.
  const char *name = info.pbsd.pbi_name;
  size_t name_size = sizeof(info.pbsd.pbi_name);
  if (info.pbsd.pbi_name[0] == '\0') {
    name = info.pbsd.pbi_comm;
    name_size = sizeof(info.pbsd.pbi_comm);
  }

  const int64_t start_time_us =
      static_cast<int64_t>(info.pbsd.pbi_start_tvsec) * 1000000 +
      info.pbsd.pbi_start_tvusec;

  ProcStat result{};
  result.pid = pid;
  result.name = std::string(name, strnlen(name, name_size));
  result.state = StatusToState(info.pbsd.pbi_status);
  result.parent_pid = info.pbsd.pbi_ppid;
  result.user_mode_ticks = MachTimeToClockTicks(info.ptinfo.pti_total_user);
  result.kernel_mode_ticks = MachTimeToClockTicks(info.ptinfo.pti_total_system);
  result.num_threads = info.ptinfo.pti_threadnum;
  // kern.boottime moves when the wall clock is set, so a process which started
  // around boot can appear to have started before it.
  const int64_t since_boot_us =
      std::max<int64_t>(0, start_time_us - BootTimeMicroseconds());
  result.start_time_ticks = static_cast<uint64_t>(
      absl::int128(since_boot_us) * ClockTicksPerSecond() / 1000000);
  result.virtual_memory_size = info.ptinfo.pti_virtual_size;
  result.resident_set_size = info.ptinfo.pti_resident_size / PageSize();
  return result;
}

std::optional<std::vector<pid_t>> ListThreads(pid_t /*pid*/) {
  return std::vector<pid_t>();
}

std::vector<pid_t> ListProcesses() {
  std::vector<pid_t> pids;
  while (true) {
    const int count = proc_listallpids(nullptr, 0);
    ABSL_PCHECK(count >= 0) << ": Failed to count processes";
    // Leave room for processes started in between.
    pids.resize(count + 64);
    const int listed = proc_listallpids(
        pids.data(), static_cast<int>(pids.size() * sizeof(pid_t)));
    ABSL_PCHECK(listed >= 0) << ": Failed to list processes";
    if (static_cast<size_t>(listed) < pids.size()) {
      pids.resize(listed);
      return pids;
    }
  }
}

}  // namespace aos::util
