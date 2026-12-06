#ifndef AOS_IPC_LIB_SIGNALFD_H_
#define AOS_IPC_LIB_SIGNALFD_H_

#include <signal.h>
#include <stdint.h>

#include <initializer_list>

#if defined(__linux__)
#include <sys/signalfd.h>
#endif

namespace aos::ipc_lib {

#if defined(__linux__)
using SignalInfo = signalfd_siginfo;
#else
// Stands in for signalfd_siginfo, with only the signal number.
struct SignalInfo {
  uint32_t ssi_signo;
};
#endif

// Class to manage a signalfd.
//
// This is the general "turn a set of signals into a readable fd" primitive
// (used e.g. by starter to watch child-process signals).  On macOS, signals
// sent to a thread (pthread_kill(3), raise(3)) aren't seen, and fault signals
// (SIGSEGV etc.) aren't blocked.
//
// For the thread-wakeup mechanism, use ThreadSignalReceiver instead.
class SignalFd {
 public:
  // Constructs a SignalFd for the provided list of signals.  Blocks the signals
  // at the same time in this thread.
  SignalFd(::std::initializer_list<unsigned int> signal_list);

  SignalFd(const SignalFd &) = delete;
  SignalFd &operator=(const SignalFd &) = delete;
  ~SignalFd();

  // Reads the next signal.  If there was an error, or no signal was waiting,
  // the resulting ssi_signo will be 0.
  SignalInfo Read();

  // Ensures the destructor will leave the specific signal blocked.  This can be
  // helpful if the signal is sent asynchronously, such that it may arrive after
  // this object is destroyed, to ensure that doesn't kill the process.
  void LeaveSignalBlocked(unsigned int signal);

  // Returns the file descriptor to wait on for it to be readable.
  int fd() { return fd_; }

 private:
  int fd_ = -1;

  // The signals we blocked in the constructor.
  sigset_t blocked_mask_;

#if !defined(__linux__)
  // The signals we installed a handler for, and their old handlers.
  sigset_t handled_mask_;
  struct sigaction old_actions_[NSIG];
#endif
};

}  // namespace aos::ipc_lib

#endif  // AOS_IPC_LIB_SIGNALFD_H_
