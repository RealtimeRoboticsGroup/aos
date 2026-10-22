// Cross-platform tests for aos_sync.  The OS-specific halves live in their
// own files and are conditionally compiled in by the build file
// (aos_sync_windows_test.cc today); this file holds what is true everywhere.

#include "aos/ipc_lib/aos_sync.h"

#if !defined(_WIN32)
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <atomic>
#include <chrono>
#include <thread>

#include "gtest/gtest.h"

namespace aos::testing {

// The futex word is the ABI everything else builds on: exactly the kernel's
// 32-bit futex on Linux, and the same layout driven by the backends
// elsewhere.
static_assert(sizeof(aos_futex) == sizeof(uint32_t));
static_assert(alignof(aos_futex) >= alignof(uint32_t));
static_assert(sizeof(aos_condition) == sizeof(uint32_t));

// The TID mask and flag bits must tile the word exactly (kernel-mandated
// values on Linux; everything decodes futex snapshots with them).
static_assert((FUTEX_TID_MASK | FUTEX_WAITERS | FUTEX_OWNER_DIED) ==
              0xffffffff);
static_assert((FUTEX_TID_MASK & (FUTEX_WAITERS | FUTEX_OWNER_DIED)) == 0);

// Basic set/unset semantics of the futex API, no blocking involved.
TEST(AosSyncTest, FutexSetUnset) {
  aos_futex futex{};
  EXPECT_EQ(1, futex_unset(&futex));  // Wasn't set.
  EXPECT_GE(futex_set(&futex), 0);
  EXPECT_EQ(0, futex_unset(&futex));  // Was set.
  EXPECT_EQ(1, futex_unset(&futex));
}

#if !defined(_WIN32)
namespace {

// How WaitForSet() finished.  The values are exit statuses for a child which
// waits, since its own EXPECTs never reach the parent's test.
enum class WaitResult : int {
  kWoken = 0,
  kTimedOut = 1,
  kError = 2,
};

// Waits for futex to be set.  A missed wake runs out the 5 second timeout
// rather than making a fast wait slow, so load can't make a wake look missed.
WaitResult WaitForSet(aos_futex *futex) {
  const struct timespec timeout = {.tv_sec = 5, .tv_nsec = 0};
  while (true) {
    const int result = futex_wait_timeout(futex, &timeout);
    if (result < 0) {
      return WaitResult::kError;
    }
    if (result == 2) {
      return WaitResult::kTimedOut;
    }
    // 0 can be spurious, and 1 is a signal, so only a set futex counts.
    if (std::atomic_ref<uint32_t>(*futex).load() != 0) {
      return WaitResult::kWoken;
    }
  }
}

}  // namespace

// A thread waiting on a futex in private memory is woken by futex_set() after
// the process forks.  The fork means the page the futex is on gets copied the
// next time the parent writes to it.
TEST(AosSyncTest, WakePrivateFutexAfterFork) {
  aos_futex futex{};
  WaitResult result = WaitResult::kError;
  std::thread waiter([&futex, &result]() { result = WaitForSet(&futex); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // Keep the child around until after the wake, so the page is still shared
  // with it when the parent writes to it.
  int pipe_fds[2];
  ASSERT_EQ(0, pipe(pipe_fds));
  const pid_t child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    char c;
    close(pipe_fds[1]);
    (void)!read(pipe_fds[0], &c, 1);
    _exit(0);
  }
  close(pipe_fds[0]);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  ASSERT_GE(futex_set(&futex), 0);
  waiter.join();
  close(pipe_fds[1]);
  ASSERT_EQ(child, waitpid(child, nullptr, 0));

  EXPECT_EQ(WaitResult::kWoken, result);
}

// Like WakePrivateFutexAfterFork, but the page is written while the child has
// it and the futex is only set after the child exits.  The waiter has to be
// found after the page was copied, not just while the child shares it.
TEST(AosSyncTest, WakePrivateFutexAfterForkedChildExits) {
  struct alignas(16384) Page {
    aos_futex futex;
    uint32_t neighbour;
  };
  static Page page;
  page.futex = 0;
  WaitResult result = WaitResult::kError;
  std::thread waiter([&result]() { result = WaitForSet(&page.futex); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  int pipe_fds[2];
  ASSERT_EQ(0, pipe(pipe_fds));
  const pid_t child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    char c;
    close(pipe_fds[1]);
    (void)!read(pipe_fds[0], &c, 1);
    _exit(0);
  }
  close(pipe_fds[0]);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  std::atomic_ref<uint32_t>(page.neighbour).store(1);
  close(pipe_fds[1]);
  ASSERT_EQ(child, waitpid(child, nullptr, 0));

  ASSERT_GE(futex_set(&page.futex), 0);
  waiter.join();

  EXPECT_EQ(WaitResult::kWoken, result);
}

// A process waiting on a futex in shared memory is woken by another one
// setting it.
TEST(AosSyncTest, WakeSharedFutexFromAnotherProcess) {
  void *const memory = mmap(nullptr, sizeof(aos_futex), PROT_READ | PROT_WRITE,
                            MAP_SHARED | MAP_ANON, -1, 0);
  ASSERT_NE(MAP_FAILED, memory);
  aos_futex *const futex = new (memory) aos_futex{};

  const pid_t child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    _exit(static_cast<int>(WaitForSet(futex)));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  ASSERT_GE(futex_set(futex), 0);

  int status;
  ASSERT_EQ(child, waitpid(child, &status, 0));
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(static_cast<int>(WaitResult::kWoken), WEXITSTATUS(status))
      << (WEXITSTATUS(status) == static_cast<int>(WaitResult::kError)
              ? ": futex_wait_timeout() failed in the child."
              : ": The child wasn't woken.");
  ASSERT_EQ(0, munmap(memory, sizeof(aos_futex)));
}
#endif

}  // namespace aos::testing
