#include "aos/realtime.h"

#ifndef _WIN32
#include <fcntl.h>
#ifdef __linux__
#include <malloc.h>
#include <sys/syscall.h>
#endif
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/types.h>
#include <unistd.h>
#endif

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "absl/base/internal/raw_logging.h"
#include "absl/base/internal/sysinfo.h"
#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/synchronization/internal/create_thread_identity.h"

#include "aos/sanitizers.h"

ABSL_FLAG(
    bool, die_on_malloc, true,
    "If true, die when the application allocates memory in a RT section.");
ABSL_FLAG(bool, skip_realtime_scheduler, false,
          "If true, skip changing the scheduler.  Pretend that we changed "
          "the scheduler instead.");
ABSL_FLAG(bool, skip_locking_memory, false,
          "If true, skip locking memory.  Pretend that we did it instead.");

#if !defined(__APPLE__) && !defined(_WIN32)
namespace FLAG__namespace_do_not_use_directly_use_DECLARE_double_instead {
extern double FLAGS_tcmalloc_release_rate __attribute__((weak));
}
using FLAG__namespace_do_not_use_directly_use_DECLARE_double_instead::
    FLAGS_tcmalloc_release_rate;
#endif

#include "aos/realtime_internal.h"

namespace aos {

#ifndef _WIN32
void SetSoftRLimit(int resource, RlimT soft, SetLimitForRoot set_for_root,
                   std::string_view help_string,
                   AllowSoftLimitDecrease allow_decrease) {
  bool am_root = getuid() == 0;
  if (set_for_root == SetLimitForRoot::kYes || !am_root) {
#ifdef __linux__
    struct rlimit64 rlim;
    ABSL_PCHECK(getrlimit64(resource, &rlim) == 0)
        << ": getting limit for " << resource;
#else
    struct rlimit rlim;
    ABSL_PCHECK(getrlimit(resource, &rlim) == 0)
        << ": getting limit for " << resource;
#endif

    if (allow_decrease == AllowSoftLimitDecrease::kYes) {
      rlim.rlim_cur = soft;
    } else {
      rlim.rlim_cur = std::max(rlim.rlim_cur, soft);
    }
    rlim.rlim_max = ::std::max(rlim.rlim_max, soft);

#ifdef __linux__
    ABSL_PCHECK(setrlimit64(resource, &rlim) == 0)
        << ": changing limit for " << resource << " to " << rlim.rlim_cur
        << " with max of " << rlim.rlim_max << " (" << help_string << ")";
#else
    ABSL_PCHECK(setrlimit(resource, &rlim) == 0)
        << ": changing limit for " << resource << " to " << rlim.rlim_cur
        << " with max of " << rlim.rlim_max << " (" << help_string << ")";
#endif
  }
}
#endif

#ifndef _WIN32
void LockAllMemory() {
  CheckNotRealtime();
  // Allow locking as much as we want into RAM.
  SetSoftRLimit(RLIMIT_MEMLOCK, RLIM_INFINITY, SetLimitForRoot::kNo,
                "use --skip_locking_memory to not lock memory.");

#if defined(__linux__)
  ABSL_PCHECK(mlockall(MCL_CURRENT | MCL_FUTURE) == 0)
      << ": Failed to lock memory, use --skip_locking_memory to bypass this.  "
         "Bypassing will impact RT performance.";
#endif

#if !defined(AOS_SANITIZE_ADDRESS) && !defined(AOS_SANITIZE_MEMORY)
#ifdef __linux__
  // Don't give freed memory back to the OS.
  ABSL_CHECK_EQ(1, mallopt(M_TRIM_THRESHOLD, -1));
  // Don't use mmap for large malloc chunks.
  ABSL_CHECK_EQ(1, mallopt(M_MMAP_MAX, 0));
#endif
#endif

#if !defined(__APPLE__) && !defined(_WIN32)
  // TODO(austin): new tcmalloc does this differently...
  if (&FLAGS_tcmalloc_release_rate) {
    // Tell tcmalloc not to return memory.
    FLAGS_tcmalloc_release_rate = 0.0;
  }
#endif

  // Forces the memory pages for all the stack space that we're ever going to
  // use to be loaded into memory (so it can be locked there).
  uint8_t data[4096 * 8];
  // Not 0 because linux might optimize that to a 0-filled page.
  memset(data, 1, sizeof(data));
#ifndef _MSC_VER
  __asm__ __volatile__("" ::"m"(data));
#endif

  static const size_t kHeapPreallocSize = 512 * 1024;
  char *const heap_data = static_cast<char *>(malloc(kHeapPreallocSize));
  memset(heap_data, 1, kHeapPreallocSize);
#ifndef _MSC_VER
  __asm__ __volatile__("" ::"m"(heap_data));
#endif
  free(heap_data);
}

#endif  // !_WIN32

#ifndef _WIN32
void InitRT() {
  // Cheap and can't fail, so do it even when skipping the rest: anything that
  // later goes RT anyway can then reach every priority it is allowed.
  RaiseRealtimePriorityLimit();

  if (absl::GetFlag(FLAGS_skip_locking_memory)) {
    ABSL_LOG(WARNING) << "Ignoring request to lock all memory due to "
                         "--skip_locking_memory.";
    return;
  }

  CheckNotRealtime();
  LockAllMemory();

  if (absl::GetFlag(FLAGS_skip_realtime_scheduler)) {
    return;
  }
#ifdef __linux__
  // Only let rt processes run for 3 seconds straight.
  SetSoftRLimit(
      RLIMIT_RTTIME, 3000000, SetLimitForRoot::kYes,
      ", use --skip_realtime_scheduler to stay non-rt and bypass this "
      "warning.");
#endif
}

void RaiseRealtimePriorityLimit() {
#ifdef __linux__
  // Priorities get changed later on RT threads (the wakeup priority boost in
  // LocklessQueueWakeUpper) with a bare sched_setscheduler(), which the kernel
  // checks against the soft limit only.  Lifting the soft limit to the hard
  // limit needs no privilege, so the hard limit (systemd's LimitRTPRIO=,
  // limits.conf) is the real policy.  Raising the hard limit would need
  // CAP_SYS_RESOURCE, but anything holding that normally also holds
  // CAP_SYS_NICE, which skips the rlimit check entirely.
  struct rlimit64 rlim;
  ABSL_PCHECK(getrlimit64(RLIMIT_RTPRIO, &rlim) == 0)
      << ": getting limit for RLIMIT_RTPRIO";
  if (rlim.rlim_cur == rlim.rlim_max) {
    return;
  }
  rlim.rlim_cur = rlim.rlim_max;
  ABSL_PCHECK(setrlimit64(RLIMIT_RTPRIO, &rlim) == 0)
      << ": raising the RLIMIT_RTPRIO soft limit to " << rlim.rlim_max;
#endif
}
#endif  // !_WIN32

#ifndef _WIN32
void WriteCoreDumps() {
  // Do create core files of unlimited size.
  SetSoftRLimit(RLIMIT_CORE, RLIM_INFINITY, SetLimitForRoot::kYes, "");
}

void ExpandStackSize() {
  SetSoftRLimit(RLIMIT_STACK, 1000000, SetLimitForRoot::kYes, "",
                AllowSoftLimitDecrease::kNo);
}
#endif  // !_WIN32

// Bool to track if malloc hooks have failed to be configured.
// Exposed to platform specific files so they can set it to false on failure.
bool has_malloc_hook = true;

bool MarkRealtime(bool realtime) {
  if (realtime) {
    // For some applications (generally tools built for the host in Bazel), we
    // don't have malloc hooks available, but we also don't go realtime.  Delay
    // complaining in that case until we try to go RT and it matters.
#if !(defined(AOS_SANITIZE_ADDRESS) || defined(AOS_SANITIZE_MEMORY) || \
      defined(AOS_SANITIZE_THREAD))
    ABSL_CHECK(has_malloc_hook)
        << ": Failed to register required malloc hooks before going realtime.  "
           "Disable --die_on_malloc to continue.";
#endif
    // absl::Mutex's contended path lazily computes the spin count from
    // NumCPUs() the first time any lock in the process is contended, and on
    // Windows NumCPUs() mallocs (GetLogicalProcessorInformation into a heap
    // buffer).  If the first contended lock in the process happens to land
    // on a realtime thread, the malloc hook makes it fatal -- which is how
    // two threads reading the same absl::Flag the instant they were released
    // killed event_loop_thread_tester about one run in forty under load.
    //
    // NumCPUs() is call-once, so forcing it here, on this thread while it is
    // still non-realtime, is an atomic load on every call after the first.
    // Done on every platform rather than just Windows: a one-time
    // initialization that belongs before the realtime section belongs there
    // everywhere, even where today's implementation happens not to allocate.
    absl::base_internal::NumCPUs();
    // The contended path also creates the calling thread's absl identity the
    // first time this thread takes it, and on macOS that mallocs.  The
    // identity lives in a thread_local with a destructor, and dyld registers
    // that destructor (ThreadLocalVariables::addTermFunc) into a heap-allocated
    // list on the thread's first touch.  This is per-thread, not call-once, so
    // it has to happen here on the thread that is going realtime.
    absl::synchronization_internal::GetOrCreateCurrentThreadIdentity();
  }
  const bool prior = GetIsRealtime();
  SetIsRealtime(realtime);
  return prior;
}

void SkipMallocHook() {
  if (absl::GetFlag(FLAGS_die_on_malloc)) {
    has_malloc_hook = false;
  }
}

bool IsDieOnMallocEnabled() {
  return absl::GetFlag(FLAGS_die_on_malloc) && GetIsRealtime() &&
         has_malloc_hook;
}

void CheckRealtime() { ABSL_CHECK(GetIsRealtime()); }

void CheckNotRealtime() { ABSL_CHECK(!GetIsRealtime()); }

ScopedRealtimeRestorer::ScopedRealtimeRestorer() : prior_(GetIsRealtime()) {}

void NewHook(const void *ptr, size_t size) {
  if (GetIsRealtime()) {
    SetIsRealtime(false);
    ABSL_RAW_LOG(FATAL, "Malloced %p -> %zu bytes", ptr, size);
  }
}

void DeleteHook(const void *ptr) {
  // It is legal to call free(nullptr) unconditionally and assume that it won't
  // do anything.  Eigen does this.  So, if we are RT, ignore any of these
  // calls.
  if (GetIsRealtime() && ptr != nullptr) {
    SetIsRealtime(false);
    ABSL_RAW_LOG(FATAL, "Delete Hook %p", ptr);
  }
}

namespace {

#ifdef __linux__
// Parses a positive decimal integer out of a NUL terminated string, returning
// -1 if it isn't one.  Used instead of atoi() because this runs from a signal
// handler, and atoi() is not async-signal-safe (it may consult the locale).
int ParseTid(const char *name) {
  if (name[0] < '0' || name[0] > '9') {
    return -1;
  }
  int result = 0;
  for (const char *c = name; *c != '\0'; ++c) {
    if (*c < '0' || *c > '9') {
      return -1;
    }
    result = result * 10 + (*c - '0');
  }
  return result;
}

// struct linux_dirent64, matching the kernel ABI in include/linux/dirent.h.
// Declared here rather than relying on a libc getdents64() wrapper, which is
// only available in newer glibc.
//
// d_off is signed (s64 in the kernel, off64_t in getdents(2)) and fixed width.
// Older manpages show an unsigned long d_off, but that is struct linux_dirent
// for the legacy getdents() syscall, not this one.  We don't use d_off anyway.
struct Dirent64 {
  uint64_t d_ino;
  int64_t d_off;
  unsigned short d_reclen;
  unsigned char d_type;
  char d_name[];
};
#endif

}  // namespace

// This runs from fatal signal handlers (see the abseil AOS hooks patch), so
// every call it makes must be async-signal-safe.  That rules out opendir(),
// which allocates -- if we faulted inside malloc while holding the arena lock,
// calling it here would deadlock instead of dying.  It also rules out
// ABSL_(P)CHECK, so failures to change a thread's scheduler are ignored: we
// are already dying, and a best-effort drop beats a recursive crash.
extern "C" void aos_FatalUnsetRealtimePriority() {
  int saved_errno = errno;

  // Drop our own priority first.  We are about to do lots of work to undo
  // everything, don't get overly clever.
#ifdef __linux__
  {
    struct sched_param param;
    param.sched_priority = 0;
    sched_setscheduler(0, SCHED_OTHER, &param);
  }
#else
  FatalUnsetFakeRealtimePriority();
#endif

  SetIsRealtime(false);

  // Put all sub-tasks back to non-rt priority too.  They are about to be torn
  // down with the rest of the process, and nothing they do between now and
  // then is worth preempting a healthy RT application elsewhere on the system.
#ifdef __linux__
  // getdents(2) recommends readdir(3) over calling getdents64() directly, but
  // readdir() needs the DIR from opendir(), which mallocs it, and neither is on
  // the async-signal-safe list in signal-safety(7).  So we walk the directory
  // with the raw syscall into a stack buffer instead.
  const int fd = open("/proc/self/task", O_RDONLY | O_DIRECTORY | O_CLOEXEC, 0);
  if (fd != -1) {
    // Sized to comfortably hold a directory block's worth of entries.  We loop
    // until getdents64() reports the end, so a small buffer is only a
    // performance question, and this path is not performance sensitive.
    alignas(Dirent64) char buffer[4096];
    while (true) {
      const long bytes_read =
          syscall(SYS_getdents64, fd, buffer, sizeof(buffer));
      if (bytes_read <= 0) {
        // 0 means we reached the end.  Anything negative means we can't
        // enumerate the threads; we already dropped our own priority, which is
        // the important half, so just stop.
        break;
      }
      for (long offset = 0; offset < bytes_read;) {
        const Dirent64 *const entry =
            reinterpret_cast<const Dirent64 *>(buffer + offset);
        // Skips "." and ".." for free, since neither parses as a number.
        const int thread_id = ParseTid(entry->d_name);
        if (thread_id > 0) {
          struct sched_param param;
          param.sched_priority = 0;
          sched_setscheduler(thread_id, SCHED_OTHER, &param);
        }
        offset += entry->d_reclen;
      }
    }
    close(fd);
  }
#elif defined(__APPLE__)
#elif defined(_WIN32)
  // No equivalent on Windows.
#else
#error "Only linux, apple, and windows are supported"
#endif
  errno = saved_errno;
}

}  // namespace aos
