#if !AOS_SYNC_DEBUG
#undef NDEBUG
#define NDEBUG
#endif

// The macOS half of the futex emulation in aos_sync_portable.cc.  These are
// all built on the XNU private os_sync API provided by
// <os/os_sync_wait_on_address.h>.

#include "aos/ipc_lib/aos_sync.h"

#include <mach/mach.h>
#include <os/clock.h>
#include <os/lock.h>
#include <os/os_sync_wait_on_address.h>
#include <os/proc.h>
#include <pthread.h>

#include <atomic>
#include <cerrno>
#include <cstdint>

#include "absl/log/absl_check.h"

#include "aos/ipc_lib/aos_sync_internal.h"

namespace aos::ipc_lib::sync {

pid_t do_get_tid() {
  uint64_t tid;
  pthread_threadid_np(NULL, &tid);
  return static_cast<pid_t>(tid) & FUTEX_TID_MASK;
}

void InstallAtforkHook() {
  ABSL_PCHECK(pthread_atfork(NULL, NULL, &atfork_child) == 0)
      << ": pthread_atfork(NULL, NULL, "
      << reinterpret_cast<void *>(&atfork_child) << ") failed";
}

bool IsValidAddress(void *addr, size_t size) {
  vm_address_t address = reinterpret_cast<vm_address_t>(addr);
  vm_size_t region_size = 0;
  vm_region_basic_info_data_64_t info;
  mach_msg_type_number_t info_count = VM_REGION_BASIC_INFO_COUNT_64;
  mach_port_t object_name;

  vm_address_t target_addr = address;
  kern_return_t kr = vm_region_64(
      mach_task_self(), &address, &region_size, VM_REGION_BASIC_INFO_64,
      reinterpret_cast<vm_region_info_t>(&info), &info_count, &object_name);

  if (kr != KERN_SUCCESS) {
    return false;
  }

  // The region must contain our target address range.
  if (target_addr < address || target_addr + size > address + region_size) {
    return false;
  }

  return (info.protection & VM_PROT_READ) && (info.protection & VM_PROT_WRITE);
}

void RobustListCleanerWake(aos_futex *futex) { sys_futex_wake(futex, 1); }

namespace {

// The os_sync calls find a waiter one of two ways.  With the SHARED flags, it
// is by the VM object holding its page and the offset into it, which is what
// lets a wake in one process find a waiter in another.  Without them, it is by
// process and address, the way Linux finds waiters on private memory.
//
// Private memory can't use the SHARED flags.  fork() makes its pages
// copy-on-write, and the first write to a page while the child still has it
// moves the parent's page to a new object.  A thread which was already waiting
// stays filed under the old object, so no wake finds it, even after the child
// execs or exits.

// Whether addr is in memory which a fork()ed child shares rather than copies:
// anything mapped MAP_SHARED, or which minherit() set to VM_INHERIT_SHARE.
bool IsSharedMemory(const void *addr) {
  vm_address_t address = reinterpret_cast<vm_address_t>(addr);
  const vm_address_t target_addr = address;
  vm_size_t region_size = 0;
  vm_region_basic_info_data_64_t info;
  mach_msg_type_number_t info_count = VM_REGION_BASIC_INFO_COUNT_64;
  mach_port_t object_name;
  const kern_return_t kr = vm_region_64(
      mach_task_self(), &address, &region_size, VM_REGION_BASIC_INFO_64,
      reinterpret_cast<vm_region_info_t>(&info), &info_count, &object_name);
  // The futex is in memory we can read and write, so it is in a region.  If it
  // somehow isn't, SHARED is right for any memory but private memory across a
  // fork().
  if (kr != KERN_SUCCESS || target_addr < address) {
    return true;
  }
  return info.inheritance == VM_INHERIT_SHARE;
}

os_sync_wait_on_address_flags_t WaitFlags(const aos_futex *addr) {
  return IsSharedMemory(addr) ? OS_SYNC_WAIT_ON_ADDRESS_SHARED
                              : OS_SYNC_WAIT_ON_ADDRESS_NONE;
}

// Wakes one waiter on addr, or all of them.  Returns 0, or -1 with errno set,
// like the os_sync calls.
//
// Waiters waited with WaitFlags(addr), so this tries the SHARED flags first,
// for shared memory, and then none if that found nobody.  That is cheaper than
// IsSharedMemory() on every wake.  Every waiter on an address waits the same
// way, so once one way finds a waiter, the other has none to find.
int WakeByAddress(aos_futex *addr, bool all) {
  for (const os_sync_wake_by_address_flags_t flags :
       {OS_SYNC_WAKE_BY_ADDRESS_SHARED, OS_SYNC_WAKE_BY_ADDRESS_NONE}) {
    const int ret =
        all ? os_sync_wake_by_address_all(addr, sizeof(*addr), flags)
            : os_sync_wake_by_address_any(addr, sizeof(*addr), flags);
    if (ret == 0 || errno != ENOENT) {
      return ret;
    }
  }
  return -1;
}

}  // namespace

// macOS mutexes are always the futex word, so its backend is exactly the
// portable one.
int mutex_do_get(aos_mutex *m, bool signals_fail, uint32_t tid) {
  return portable_mutex_do_get(m, signals_fail, tid);
}

int mutex_do_trylock(aos_mutex *m, uint32_t tid, my_robust_list::Adder *adder) {
  return portable_mutex_do_trylock(m, tid, adder);
}

void mutex_do_unlock(aos_mutex *m, uint32_t tid) {
  return portable_mutex_do_unlock(m, tid);
}

int wait_on_address(aos_futex *addr1, int val1,
                    const struct timespec *timeout) {
  int ret;
  if (timeout != nullptr) {
    // Match Linux's FUTEX_WAIT semantics: the timespec is a *relative* timeout.
    // Callers that want an absolute deadline (e.g. the OSX condition_wait
    // path) must convert to a relative duration before calling.
    //
    // OS_CLOCK_MACH_ABSOLUTE_TIME is nanoseconds, not the mach_absolute_time()
    // ticks the name suggests, so the timeout goes through unconverted.
    // mach_wait_until() and EVFILT_TIMER with NOTE_MACHTIME do take ticks, and
    // ToMachTicks() converts for them.  Measured on an M4 (timebase 125/3):
    // 50ms wants 50000000, and the 1200000 ticks it works out to returns after
    // 1.5ms.  x86_64 has a 1:1 timebase, so the units coincide there.
    int64_t timeout_ns = static_cast<int64_t>(timeout->tv_sec) * 1000000000LL +
                         static_cast<int64_t>(timeout->tv_nsec);
    if (timeout_ns <= 0) {
      return -ETIMEDOUT;
    }
    ret = os_sync_wait_on_address_with_timeout(
        addr1, val1, sizeof(*addr1), WaitFlags(addr1),
        OS_CLOCK_MACH_ABSOLUTE_TIME, static_cast<uint64_t>(timeout_ns));
  } else {
    ret =
        os_sync_wait_on_address(addr1, val1, sizeof(*addr1), WaitFlags(addr1));
  }

  // Per <os/os_sync_wait_on_address.h>, any non-negative return indicates
  // success -- the value is the number of waiters that remain blocked on the
  // address after this thread was woken. The Linux FUTEX_WAIT contract
  // doesn't expose that count, so we normalize any success to 0.
  if (ret >= 0) return 0;
  // Per <os/os_sync_wait_on_address.h>, EFAULT can be returned as a transient
  // error (e.g. low-memory / page-fault races) even for a valid address, and
  // the documented contract is for the caller to retry. Map it to
  // -EWOULDBLOCK so the existing wait/retry loops handle it like a spurious
  // wake instead of ABSL_LOG(FATAL)ing.
  if (errno == EFAULT) return -EWOULDBLOCK;
  return -errno;
}

// Used by both normal wake and unlock_pi.
//
// Return value mirrors the Linux FUTEX_WAKE return contract as closely as macOS
// allows:
//   >= 0 : number of waiters that were woken (approximate, see below).
//   <  0 : -errno.
//
// `val1` mirrors the Linux FUTEX_WAKE semantics as closely as macOS allows:
//   1 : wake 1 waiter
//   any other value: wake all waiters
//
// The os_sync_wake_by_address_{any,all} APIs only report success (0) or
// failure (-1 with errno), and in particular ENOENT when there were no
// waiters. They don't tell us how many threads were actually woken, so we
// approximate "success" as 1 -- enough to let callers distinguish
// "woke at least one" from "woke none" from "error".
int sys_futex_wake(aos_futex *addr1, int val1) {
  const int ret = WakeByAddress(addr1, val1 != 1);
  if (ret == 0) {
    return 1;
  }
  if (errno == ENOENT) {
    // No waiters; nothing was woken. Matches Linux FUTEX_WAKE's return of 0.
    return 0;
  }
  return -errno;
}

int sys_futex_unlock_pi(aos_futex *addr1) {
  // Just wake as we are not using PI locks on macOS.
  // Also clear the lock value because mutex_unlock expects us to do it if it
  // called us.
  std::atomic_ref<uint32_t>(*addr1).store(0, std::memory_order_release);
  const int ret = WakeByAddress(addr1, false);
  if (ret == 0 || errno == ENOENT) {
    // Success, or there were simply no waiters to wake (which is normal when
    // the last unlock races with an interrupted waiter). Match Linux
    // FUTEX_UNLOCK_PI's 0-on-success contract.
    return 0;
  }
  return -errno;
}

}  // namespace aos::ipc_lib::sync

// The rest of this is part of the public interface, which lives at the global
// scope.
uint32_t mutex_owner_from_value(uint32_t value) {
  return value & FUTEX_TID_MASK;
}
