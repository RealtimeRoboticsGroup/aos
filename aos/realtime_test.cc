#include "aos/realtime.h"

#ifndef _WIN32
#include <unistd.h>
#endif
#ifdef __linux__
#include <sys/resource.h>
#endif

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <semaphore>
#include <thread>

#include "absl/base/internal/raw_logging.h"
#include "absl/debugging/failure_signal_handler.h"
#include "absl/flags/declare.h"
#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/str_cat.h"
#include "absl/synchronization/mutex.h"
#include "gtest/gtest.h"

#include "aos/init.h"
#include "aos/sanitizers.h"

ABSL_DECLARE_FLAG(bool, die_on_malloc);

namespace aos::testing {

// Tests that ScopedRealtime handles the simple case.
TEST(RealtimeTest, ScopedRealtime) {
  CheckNotRealtime();
  {
    ScopedRealtime rt;
    CheckRealtime();
  }
  CheckNotRealtime();
}

// Tests that ScopedRealtime handles nesting.
TEST(RealtimeTest, DoubleScopedRealtime) {
  CheckNotRealtime();
  {
    ScopedRealtime rt;
    CheckRealtime();
    {
      ScopedRealtime rt2;
      CheckRealtime();
    }
    CheckRealtime();
  }
  CheckNotRealtime();
}

// Tests that ScopedRealtime handles nesting with ScopedNotRealtime.
TEST(RealtimeTest, ScopedNotRealtime) {
  CheckNotRealtime();
  {
    ScopedRealtime rt;
    CheckRealtime();
    {
      ScopedNotRealtime nrt;
      CheckNotRealtime();
    }
    CheckRealtime();
  }
  CheckNotRealtime();
}

// Tests that ScopedRealtimeRestorer works both when starting RT and nonrt.
TEST(RealtimeTest, ScopedRealtimeRestorer) {
  CheckNotRealtime();
  {
    ScopedRealtime rt;
    CheckRealtime();
    {
      ScopedRealtimeRestorer restore;
      CheckRealtime();

      MarkRealtime(false);
      CheckNotRealtime();
    }
    CheckRealtime();
  }
  CheckNotRealtime();

  {
    ScopedRealtimeRestorer restore;
    CheckNotRealtime();

    MarkRealtime(true);
    CheckRealtime();
  }
  CheckNotRealtime();
}

// Tests that getters and setters properly interact with thread realtime
// priority.
TEST(RealtimeTest, GetSetRealtimePriority) {
  UnsetCurrentThreadRealtimePriority();
  EXPECT_EQ(GetCurrentThreadRealtimePriority(), 0);
  SetCurrentThreadRealtimePriority(30);
  EXPECT_EQ(GetCurrentThreadRealtimePriority(), 30);
  UnsetCurrentThreadRealtimePriority();
}

// Tests that getters and setters properly interact with thread scheduling
// policy.
TEST(RealtimeTest, GetSetSchedulingPolicy) {
  UnsetCurrentThreadRealtimePriority();
  EXPECT_EQ(GetCurrentThreadSchedulingPolicy(), SCHED_OTHER);
  SetCurrentThreadRealtimePriority(1, SCHED_FIFO);
  EXPECT_EQ(GetCurrentThreadSchedulingPolicy(), SCHED_FIFO);
  SetCurrentThreadRealtimePriority(1, SCHED_RR);
  EXPECT_EQ(GetCurrentThreadSchedulingPolicy(), SCHED_RR);
  UnsetCurrentThreadRealtimePriority();
}

#ifdef __linux__
// Tests that RaiseRealtimePriorityLimit() lifts the soft RLIMIT_RTPRIO to the
// hard limit, so that a bare SetCurrentThreadRealtimePriorityLowLevel
// (what the wakeup priority boost uses) can reach any priority the hard limit
// allows.
TEST(RealtimeTest, RaiseRealtimePriorityLimit) {
  struct rlimit64 rlim;
  ASSERT_EQ(getrlimit64(RLIMIT_RTPRIO, &rlim), 0);
  // Root isn't bound by RLIMIT_RTPRIO, so the refusal below can't be shown.
  if (getuid() == 0 || rlim.rlim_max < 2) {
    GTEST_SKIP() << "Needs a non-root user with a hard RLIMIT_RTPRIO >= 2";
  }
  const struct rlimit64 original = rlim;

  const int priority = static_cast<int>(std::min<rlim64_t>(rlim.rlim_max, 99));
  UnsetCurrentThreadRealtimePriority();

  // With the soft limit below the priority, the bare call is refused.
  rlim.rlim_cur = 1;
  ASSERT_EQ(setrlimit64(RLIMIT_RTPRIO, &rlim), 0);
  EXPECT_EQ(SetCurrentThreadRealtimePriorityLowLevel(priority, SCHED_FIFO), -1);
  EXPECT_EQ(errno, EPERM);

  RaiseRealtimePriorityLimit();

  ASSERT_EQ(getrlimit64(RLIMIT_RTPRIO, &rlim), 0);
  EXPECT_EQ(rlim.rlim_cur, rlim.rlim_max);
  EXPECT_EQ(rlim.rlim_max, original.rlim_max);

  EXPECT_EQ(SetCurrentThreadRealtimePriorityLowLevel(priority, SCHED_FIFO), 0)
      << strerror(errno);
  EXPECT_EQ(GetCurrentThreadRealtimePriority(), priority);
  UnsetCurrentThreadRealtimePriority();

  ASSERT_EQ(setrlimit64(RLIMIT_RTPRIO, &original), 0);
}
#endif

#ifdef __linux__
// Tests that the fatal-path unset drops every thread in the process, not just
// the one which is dying.  Sibling threads are about to be torn down with the
// rest of the process, and nothing they do in the meantime is worth preempting
// healthy realtime work elsewhere on the system.
//
// This also covers the /proc/self/task walk, which uses raw open()/getdents64()
// rather than opendir() so that it stays async-signal-safe for the fatal signal
// handler.
TEST(RealtimeTest, FatalUnsetRealtimePriorityDropsEveryThread) {
  std::atomic<pid_t> sibling_tid{0};
  std::atomic<int> sibling_set_result{0};
  std::atomic<bool> sibling_ready{false};
  std::atomic<bool> done{false};

  std::thread sibling([&]() {
    sibling_tid = GetThreadId();
    sibling_set_result =
        SetCurrentThreadRealtimePriorityLowLevel(1, SCHED_FIFO);
    sibling_ready = true;
    while (!done.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });

  while (!sibling_ready.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (sibling_set_result.load() != 0) {
    done = true;
    sibling.join();
    FAIL() << "Failed to make the sibling thread realtime";
  }

  // NO_MODE keeps the malloc hooks off, so gtest can keep allocating while we
  // are on the realtime scheduler.
  SetCurrentThreadRealtimePriority(1, SCHED_FIFO, RealtimePolicy::NO_MODE);
  ASSERT_EQ(sched_getscheduler(0), SCHED_FIFO);
  ASSERT_EQ(sched_getscheduler(sibling_tid.load()), SCHED_FIFO);

  aos_FatalUnsetRealtimePriority();

  EXPECT_EQ(sched_getscheduler(0), SCHED_OTHER);
  EXPECT_EQ(sched_getscheduler(sibling_tid.load()), SCHED_OTHER);

  done = true;
  sibling.join();
}
#endif  // __linux__

// Malloc hooks don't work with asan, msan, or tsan.
#if !defined(AOS_SANITIZE_MEMORY) && !defined(AOS_SANITIZE_ADDRESS) && \
    !defined(AOS_SANITIZE_THREAD)

// Tests that ABSL_CHECK statements give real error messages rather than die on
// malloc.
TEST(RealtimeDeathTest, Check) {
  EXPECT_DEATH(
      {
        ScopedRealtime rt;
        ABSL_CHECK_EQ(1, 2) << ": Numbers aren't equal.";
      },
      "Numbers aren't equal");
  EXPECT_DEATH(
      {
        ScopedRealtime rt;
        ABSL_CHECK_GT(1, 2) << ": Cute error message";
      },
      "Cute error message");
}

// Tests that ABSL_CHECK statements give real error messages rather than die on
// malloc.
TEST(RealtimeDeathTest, Fatal) {
  EXPECT_DEATH(
      {
        ScopedRealtime rt;
        ABSL_LOG(FATAL) << "Cute message here";
      },
      "Cute message here");
}

TEST(RealtimeDeathTest, Malloc) {
  EXPECT_DEATH(
      {
        ScopedRealtime rt;
        volatile int *a = reinterpret_cast<volatile int *>(malloc(sizeof(int)));
        *a = 5;
        EXPECT_EQ(*a, 5);
      },
      "RAW: Malloced");
}

// The first *contended* absl::Mutex lock in a process runs a one-time
// initialization (absl::base_internal::NumCPUs(), to size the spin loop) that
// mallocs on Windows, and the first contended lock on each *thread* creates
// that thread's absl identity, which mallocs on macOS.  If either lands on a
// realtime thread, the malloc hook kills the process.  MarkRealtime() forces
// both before the thread goes realtime; this pins that.
//
// A death test because the property is per-process: the child is a fresh
// process, so the lock below really is its first contended one.  Everything
// before the realtime section is std:: rather than absl:: on purpose -- an
// absl::Notification would take an absl::Mutex of its own and could warm
// the initialization early, and the test would prove nothing.
TEST(RealtimeDeathTest, FirstContendedMutexLockDoesNotMalloc) {
  EXPECT_EXIT(
      {
        absl::Mutex mu;
        std::binary_semaphore holder_has_lock(0);
        std::binary_semaphore main_is_locking(0);
        std::thread holder([&]() {
          mu.lock();
          holder_has_lock.release();
          main_is_locking.acquire();
          // Keep the lock long enough for the main thread to get from its
          // release() into lock() and fail the fast path.  Microseconds
          // against 50ms; and too short would only make this test vacuous,
          // never wrong.  The holder cannot wait for the main thread instead,
          // because the main thread is about to block on it.
          std::this_thread::sleep_for(std::chrono::milliseconds(50));
          mu.unlock();
        });
        holder_has_lock.acquire();
        {
          ScopedRealtime rt;
          main_is_locking.release();
          // Held by the other thread, so this is the contended slow path.
          mu.lock();
          mu.unlock();
        }
        holder.join();
        exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(RealtimeDeathTest, Realloc) {
  EXPECT_DEATH(
      {
        void *a = malloc(sizeof(int));
        ScopedRealtime rt;
        volatile int *b =
            reinterpret_cast<volatile int *>(realloc(a, sizeof(int) * 2));
        *b = 5;
        EXPECT_EQ(*b, 5);
      },
      "RAW: Malloced");
}

TEST(RealtimeDeathTest, Calloc) {
  EXPECT_DEATH(
      {
        ScopedRealtime rt;
        volatile int *a =
            reinterpret_cast<volatile int *>(calloc(1, sizeof(int)));
        *a = 5;
        EXPECT_EQ(*a, 5);
      },
      "RAW: Malloced");
}

TEST(RealtimeDeathTest, New) {
  EXPECT_DEATH(
      {
        ScopedRealtime rt;
        volatile int *a = new int;
        *a = 5;
        EXPECT_EQ(*a, 5);
      },
      "RAW: Malloced");
}

TEST(RealtimeDeathTest, NewArray) {
  EXPECT_DEATH(
      {
        ScopedRealtime rt;
        volatile int *a = new int[3];
        *a = 5;
        EXPECT_EQ(*a, 5);
      },
      "RAW: Malloced");
}

#ifndef _WIN32
// Tests that the signal handler drops RT permission and prints out a real
// backtrace instead of crashing on the resulting mallocs.
TEST(RealtimeDeathTest, SignalHandler) {
  EXPECT_DEATH(
      {
        ScopedRealtime rt;
        int x = reinterpret_cast<const volatile int *>(0)[0];
        ABSL_LOG(INFO) << x;
      },
      "\\*\\*\\* SIGSEGV received at .*");
}
#endif

// Tests that ABSL_RAW_LOG(FATAL) explodes properly.
TEST(RealtimeDeathTest, RawFatal) {
  EXPECT_DEATH(
      {
        ScopedRealtime rt;
        ABSL_RAW_LOG(FATAL, "Cute message here\n");
      },
      "Cute message here");
}

#ifndef _WIN32

namespace {

// Async-signal-safe report of the current scheduling policy, so the death
// tests below can observe it from contexts where the process is already dying
// and nothing which allocates is safe to call.
void ReportSchedulingPolicy() {
  char buffer[64];
  const int size =
      snprintf(buffer, sizeof(buffer), "\npolicy while dying: %d\n",
               GetCurrentThreadSchedulingPolicy());
  if (size > 0) {
    // Nothing useful to do if this fails; we are on our way out.
    [[maybe_unused]] const ssize_t written =
        write(STDERR_FILENO, buffer, static_cast<size_t>(size));
  }
}

void SchedulingPolicyAbortHook(const char * /*file*/, int /*line*/,
                               const char * /*buf_start*/,
                               const char * /*prefix_end*/,
                               const char * /*buf_end*/) {
  ReportSchedulingPolicy();
}

void SchedulingPolicySignalHandler(int /*signo*/) {
  ReportSchedulingPolicy();
  _exit(1);
}

}  // namespace

// Tests that ABSL_RAW_LOG(FATAL) leaves the realtime scheduler before it
// formats and writes anything.  It aborts without going through LogMessage, so
// it needs its own hook to do this.
TEST(RealtimeDeathTest, RawFatalDropsRealtimePriority) {
  EXPECT_DEATH(
      {
        // The abort hook runs after the message is written, which is after the
        // drop we are checking for.
        absl::raw_log_internal::RegisterAbortHook(SchedulingPolicyAbortHook);

        SetCurrentThreadRealtimePriority(1, SCHED_FIFO,
                                         RealtimePolicy::NO_MODE);
        ABSL_RAW_LOG(FATAL, "Dying now\n");
      },
      absl::StrCat("policy while dying: ", SCHED_OTHER));
}

// Tests that a fatal signal drops us off the realtime scheduler before abseil
// symbolizes the backtrace.  That work is unbounded, and doing it at realtime
// priority lets a dying process starve healthy realtime work elsewhere.
TEST(RealtimeDeathTest, SignalHandlerDropsRealtimePriority) {
  EXPECT_DEATH(
      {
        // Install our handler first, then re-install abseil's asking it to
        // chain.  Abseil's handler then runs first (dropping us off RT) and
        // ours observes the result.
        struct sigaction action;
        memset(&action, 0, sizeof(action));
        action.sa_handler = SchedulingPolicySignalHandler;
        ABSL_PCHECK(sigaction(SIGSEGV, &action, nullptr) == 0);

        absl::FailureSignalHandlerOptions options;
        options.call_previous_handler = true;
        absl::InstallFailureSignalHandler(options);

        SetCurrentThreadRealtimePriority(1, SCHED_FIFO,
                                         RealtimePolicy::NO_MODE);
        int x = reinterpret_cast<const volatile int *>(0)[0];
        ABSL_LOG(INFO) << x;
      },
      absl::StrCat("policy while dying: ", SCHED_OTHER));
}

#endif  // !_WIN32

#endif  // !defined(AOS_SANITIZE_MEMORY) && !defined(AOS_SANITIZE_ADDRESS) &&
        // !defined(AOS_SANITIZE_THREAD)

#if !defined(__APPLE__) && !defined(_WIN32)
// Tests that we see which CPUs we tried to set when it fails. This can be
// useful for debugging.
TEST(RealtimeDeathTest, SetAffinityErrorMessage) {
  EXPECT_DEATH(
      { SetCurrentThreadAffinity(MakeCpusetFromCpus({1000})); },
      "sched_setaffinity\\(0, sizeof\\(cpu_set_t\\), "
      "cpuset\\.native_handle\\(\\)\\) == 0 "
      "\\{CPUs 1000\\}: Invalid argument");
  EXPECT_DEATH(
      { SetCurrentThreadAffinity(MakeCpusetFromCpus({1000, 1001})); },
      "sched_setaffinity\\(0, sizeof\\(cpu_set_t\\), "
      "cpuset\\.native_handle\\(\\)\\) == 0 "
      "\\{CPUs 1000, 1001\\}: Invalid argument");
}
#endif

// Tests CpuSet functionality.
TEST(CpuSetTest, BasicFunctionality) {
  CpuSet s;
  EXPECT_TRUE(s.Empty());
  for (int i = 0; i < static_cast<int>(CpuSet::kSize); ++i) {
    EXPECT_FALSE(s.IsSet(i));
  }

  s.Set(1);
  EXPECT_FALSE(s.Empty());
  EXPECT_TRUE(s.IsSet(1));
  EXPECT_FALSE(s.IsSet(0));

  s.Set(10);
  EXPECT_TRUE(s.IsSet(1));
  EXPECT_TRUE(s.IsSet(10));
  EXPECT_FALSE(s.IsSet(9));

  s.Clear(1);
  EXPECT_FALSE(s.IsSet(1));
  EXPECT_TRUE(s.IsSet(10));
  EXPECT_FALSE(s.Empty());

  s.Clear();
  EXPECT_TRUE(s.Empty());
  EXPECT_FALSE(s.IsSet(10));
}

TEST(CpuSetTest, Equality) {
  CpuSet s1;
  CpuSet s2;

  EXPECT_EQ(s1, s2);

  s1.Set(1);
  EXPECT_NE(s1, s2);

  s2.Set(1);
  EXPECT_EQ(s1, s2);

  s1.Set(2);
  EXPECT_NE(s1, s2);
}

TEST(CpuSetTest, Stringify) {
  CpuSet s;
  EXPECT_EQ(absl::StrFormat("%v", s), "{CPUs }");
  s.Set(1);
  EXPECT_EQ(absl::StrFormat("%v", s), "{CPUs 1}");
  s.Set(3);
  // Iteration order usually 0..N
  EXPECT_EQ(absl::StrFormat("%v", s), "{CPUs 1, 3}");
}

TEST(CpuSetTest, MakeCpusetFromCpus) {
  CpuSet s = MakeCpusetFromCpus({1, 3});
  EXPECT_TRUE(s.IsSet(1));
  EXPECT_TRUE(s.IsSet(3));
  EXPECT_FALSE(s.IsSet(2));
  EXPECT_EQ(absl::StrFormat("%v", s), "{CPUs 1, 3}");
}

}  // namespace aos::testing

// We need a special gtest main to force die_on_malloc support on.  Otherwise
// we can't test ABSL_CHECK statements before turning die_on_malloc on globally.
GTEST_API_ int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);

#if !defined(AOS_SANITIZE_MEMORY) && !defined(AOS_SANITIZE_ADDRESS) && \
    !defined(AOS_SANITIZE_THREAD)
  absl::SetFlag(&FLAGS_die_on_malloc, true);
#endif

  aos::InitGoogle(&argc, &argv);

  return RUN_ALL_TESTS();
}
