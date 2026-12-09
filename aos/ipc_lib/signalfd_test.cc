#include "aos/ipc_lib/signalfd.h"

#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <memory>
#include <thread>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "gtest/gtest.h"

#include "aos/testing/test_logging.h"

namespace aos::ipc_lib::testing {

// Tests in this file use separate threads to isolate all manipulation of signal
// masks between test cases.

// Verify that SignalFd will leave signals unblocked if we ask it to.
TEST(SignalFdTest, LeaveSignalBlocked) {
  ::aos::testing::EnableTestLogging();
  std::thread thread([]() {
    {
      sigset_t test_mask;
      ABSL_CHECK_EQ(0, sigemptyset(&test_mask));
      ABSL_CHECK_EQ(0, sigaddset(&test_mask, SIGUSR1));
      ABSL_PCHECK(pthread_sigmask(SIG_BLOCK, &test_mask, nullptr) == 0);
    }
    SignalFd({SIGUSR1});
    {
      sigset_t blocked_now;
      ABSL_PCHECK(pthread_sigmask(SIG_BLOCK, nullptr, &blocked_now) == 0);
      ASSERT_TRUE(sigismember(&blocked_now, SIGUSR1));
    }
  });
  thread.join();
}

// Verify that SignalFd actually blocks the requested signals, and unblocks them
// afterwards.
TEST(SignalFdTest, BlockSignal) {
  ::aos::testing::EnableTestLogging();
  std::thread thread([]() {
    {
      sigset_t blocked_now;
      ABSL_PCHECK(pthread_sigmask(SIG_BLOCK, nullptr, &blocked_now) == 0);
      ASSERT_FALSE(sigismember(&blocked_now, SIGUSR1));
    }
    {
      SignalFd signalfd({SIGUSR1});
      sigset_t blocked_now;
      ABSL_PCHECK(pthread_sigmask(SIG_BLOCK, nullptr, &blocked_now) == 0);
      ASSERT_TRUE(sigismember(&blocked_now, SIGUSR1));
    }
    {
      sigset_t blocked_now;
      ABSL_PCHECK(pthread_sigmask(SIG_BLOCK, nullptr, &blocked_now) == 0);
      ASSERT_FALSE(sigismember(&blocked_now, SIGUSR1));
    }
  });
  thread.join();
}

namespace {
// Waits up to a second for the fd to be readable.
bool WaitReadable(int fd) {
  struct pollfd pfd = {.fd = fd, .events = POLLIN, .revents = 0};
  return poll(&pfd, 1, 1000) == 1 && (pfd.revents & POLLIN);
}

bool IsPending(int signal) {
  sigset_t pending;
  ABSL_PCHECK(sigpending(&pending) == 0);
  return sigismember(&pending, signal);
}
}  // namespace

// The tests which send a signal stay on the main thread, so it is the one
// which gets the signal.

// Verify that a signal sent to us makes the fd readable, comes out of Read(),
// and is no longer pending afterwards.
TEST(SignalFdTest, ReadSignal) {
  ::aos::testing::EnableTestLogging();
  SignalFd signalfd({SIGUSR1, SIGUSR2});
  EXPECT_EQ(0u, signalfd.Read().ssi_signo);

  ABSL_PCHECK(kill(getpid(), SIGUSR2) == 0);
  ASSERT_TRUE(WaitReadable(signalfd.fd()));
  EXPECT_EQ(static_cast<uint32_t>(SIGUSR2), signalfd.Read().ssi_signo);
  EXPECT_FALSE(IsPending(SIGUSR2));
  EXPECT_EQ(0u, signalfd.Read().ssi_signo);
}

// Verify that a signal is read, and isn't left pending, with another thread
// running which inherited the mask.
TEST(SignalFdTest, ReadSignalWithAnotherThread) {
  ::aos::testing::EnableTestLogging();
  SignalFd signalfd({SIGUSR1});
  std::atomic<bool> done{false};
  std::thread thread([&done]() {
    while (!done.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_FALSE(IsPending(SIGUSR1));
  });

  for (int i = 0; i < 10; ++i) {
    ABSL_PCHECK(kill(getpid(), SIGUSR1) == 0);
    ASSERT_TRUE(WaitReadable(signalfd.fd()));
    EXPECT_EQ(static_cast<uint32_t>(SIGUSR1), signalfd.Read().ssi_signo);
    EXPECT_FALSE(IsPending(SIGUSR1));
  }
  done.store(true);
  thread.join();
}

namespace {
std::atomic<int> other_handler_runs{0};
void CountSignal(int) { ++other_handler_runs; }
}  // namespace

// Verify that a handler installed after the SignalFd, like the one ShmEventLoop
// installs for SIGTERM in starterd, doesn't get the signal instead.
TEST(SignalFdTest, OtherHandlerDoesNotRun) {
  ::aos::testing::EnableTestLogging();
  SignalFd signalfd({SIGUSR1});
  struct sigaction action, old_action;
  std::memset(&action, 0, sizeof(action));
  action.sa_handler = CountSignal;
  ABSL_CHECK_EQ(0, sigemptyset(&action.sa_mask));
  ABSL_PCHECK(sigaction(SIGUSR1, &action, &old_action) == 0);

  ABSL_PCHECK(kill(getpid(), SIGUSR1) == 0);
  ASSERT_TRUE(WaitReadable(signalfd.fd()));
  EXPECT_EQ(static_cast<uint32_t>(SIGUSR1), signalfd.Read().ssi_signo);
  EXPECT_EQ(0, other_handler_runs.load());

  ABSL_PCHECK(sigaction(SIGUSR1, &old_action, nullptr) == 0);
}

// Verify that a signal which was already pending when the SignalFd was made is
// reported.
TEST(SignalFdTest, ReadAlreadyPendingSignal) {
  ::aos::testing::EnableTestLogging();
  sigset_t test_mask;
  ABSL_CHECK_EQ(0, sigemptyset(&test_mask));
  ABSL_CHECK_EQ(0, sigaddset(&test_mask, SIGUSR1));
  ABSL_PCHECK(pthread_sigmask(SIG_BLOCK, &test_mask, nullptr) == 0);
  ABSL_PCHECK(kill(getpid(), SIGUSR1) == 0);
  ASSERT_TRUE(IsPending(SIGUSR1));
  {
    SignalFd signalfd({SIGUSR1});
    ASSERT_TRUE(WaitReadable(signalfd.fd()));
    EXPECT_EQ(static_cast<uint32_t>(SIGUSR1), signalfd.Read().ssi_signo);
    EXPECT_FALSE(IsPending(SIGUSR1));
    // Reported once, like a signalfd does.
    EXPECT_EQ(0u, signalfd.Read().ssi_signo);
  }
  ABSL_PCHECK(pthread_sigmask(SIG_UNBLOCK, &test_mask, nullptr) == 0);
}

// Verify that the fd isn't inherited across exec.
TEST(SignalFdTest, CloseOnExec) {
  ::aos::testing::EnableTestLogging();
  SignalFd signalfd({SIGUSR1});
  const int flags = fcntl(signalfd.fd(), F_GETFD);
  ABSL_PCHECK(flags != -1);
  EXPECT_TRUE(flags & FD_CLOEXEC);
}

// Verify that listing a signal twice still leaves the handler it had before
// once the SignalFd is gone.
TEST(SignalFdTest, DuplicateSignalKeepsHandler) {
  ::aos::testing::EnableTestLogging();
  struct sigaction action, old_action;
  std::memset(&action, 0, sizeof(action));
  action.sa_handler = CountSignal;
  ABSL_CHECK_EQ(0, sigemptyset(&action.sa_mask));
  ABSL_PCHECK(sigaction(SIGUSR2, &action, &old_action) == 0);

  {
    SignalFd signalfd({SIGUSR2, SIGUSR2});
  }

  struct sigaction now;
  ABSL_PCHECK(sigaction(SIGUSR2, nullptr, &now) == 0);
  EXPECT_EQ(&CountSignal, now.sa_handler);

  ABSL_PCHECK(sigaction(SIGUSR2, &old_action, nullptr) == 0);
}

// Verify that SignalFd responds correctly when some other code unblocks one of
// its signals.
TEST(SignalFdDeathTest, ExternalUnblockSignal) {
  ::aos::testing::EnableTestLogging();
  auto t = []() {
    SignalFd signalfd({SIGUSR1});
    sigset_t test_mask;
    ABSL_CHECK_EQ(0, sigemptyset(&test_mask));
    ABSL_CHECK_EQ(0, sigaddset(&test_mask, SIGUSR1));
    ABSL_PCHECK(pthread_sigmask(SIG_UNBLOCK, &test_mask, nullptr) == 0);
  };
  EXPECT_DEATH(
      { t(); }, "Some other code unblocked one or more of our signals");
}

}  // namespace aos::ipc_lib::testing
