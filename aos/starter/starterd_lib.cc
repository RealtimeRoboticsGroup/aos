#include "aos/starter/starterd_lib.h"

#include <string.h>

#if defined(__linux__)
#include <linux/magic.h>
#include <sys/vfs.h>
#endif

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <functional>
#include <optional>
#include <ostream>
#include <set>
#include <string_view>
#include <thread>
#include <utility>

#include "absl/flags/declare.h"
#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/numbers.h"
#include "absl/strings/str_cat.h"
#include "flatbuffers/buffer.h"
#include "flatbuffers/flatbuffer_builder.h"
#include "flatbuffers/string.h"
#include "flatbuffers/vector.h"

#include "aos/events/context.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/util/file.h"

#if SYSTEMD_AVAILABLE
#include "systemd/sd-daemon.h"
#endif

// FLAGS_shm_base is defined elsewhere, declare it here so it can be used
// to override the shared memory folder for unit testing.
ABSL_DECLARE_FLAG(std::string, shm_base);
// FLAGS_permissions is defined elsewhere, declare it here so it can be used
// to set the file permissions on the shared memory block.
ABSL_DECLARE_FLAG(uint32_t, permissions);

#if SYSTEMD_AVAILABLE
ABSL_FLAG(bool, systemd_watchdog, true,
          "If true, poke the systemd watchdog to keep it happy.");
#endif

ABSL_FLAG(uint32_t, queue_initialization_threads, 0,
          "Number of threads to spin up to initialize the queue.  0 means "
          "use the main thread.");
ABSL_DECLARE_FLAG(bool, enable_ftrace);
ABSL_FLAG(double, starterd_shutdown_timeout, 5.0,
          "Time, in seconds, to wait for everything to shut down when starterd "
          "is cleaning up. When running with large numbers of processes, you "
          "may need a longer timeout than the default.");

namespace aos::starter {

namespace {

// Reads nr_hugepages from file; -1 on failure.
long ReadNrHugePages(const std::filesystem::path &file) {
  const std::optional<std::string> contents =
      util::MaybeReadFileToString(file.string());
  if (!contents.has_value()) {
    return -1;
  }
  long value;
  if (!absl::SimpleAtoi(*contents, &value)) {
    return -1;
  }
  return value;
}

// Writes value to the nr_hugepages file.  Dies if it can't be opened (e.g.
// not running as root).  A short grant isn't a write error; the read-back in
// EnsureHugePages catches it.
void WriteNrHugePages(const std::filesystem::path &file, long value) {
  util::WriteStringToFileOrDie(file.string(), absl::StrCat(value));
}

}  // namespace

const aos::Channel *StatusChannelForNode(const aos::Configuration *config,
                                         const aos::Node *node) {
  return configuration::GetChannel<Status>(config, "/aos", "", node);
}
const aos::Channel *StarterRpcChannelForNode(const aos::Configuration *config,
                                             const aos::Node *node) {
  return configuration::GetChannel<StarterRpc>(config, "/aos", "", node);
}

void ReserveHugePages(const aos::Configuration *config, const aos::Node *node) {
  if (!config->has_shm_hugepage_base()) {
    return;
  }
  const std::string base = config->shm_hugepage_base()->str();

#if defined(__linux__)
  struct statfs sfs;
  ABSL_PCHECK(statfs(base.c_str(), &sfs) == 0)
      << ": shm_hugepage_base " << base << " is not accessible";
  ABSL_CHECK(sfs.f_type == static_cast<decltype(sfs.f_type)>(HUGETLBFS_MAGIC))
      << ": shm_hugepage_base " << base << " is not on a hugetlbfs mount";
  const size_t huge_page_size = sfs.f_bsize;

  const size_t needed = aos::ipc_lib::HugePagesNeededForNode(
      config, node, config->shm_hugepage_threshold(), huge_page_size);

  ABSL_CHECK(EnsureHugePages(needed))
      << ": Failed to reserve " << needed
      << " huge pages for queues >= " << config->shm_hugepage_threshold()
      << " bytes under " << base;
  ABSL_LOG(INFO) << "Reserved " << needed << " huge pages ("
                 << (needed * huge_page_size >> 20)
                 << " MiB) for large shm queues; nr_hugepages="
                 << ReadNrHugePages("/proc/sys/vm/nr_hugepages");
#else
  // Only Linux has hugetlbfs, and shm_mapping won't map a queue from it
  // anywhere else either.
  (void)node;
  ABSL_LOG(FATAL) << "shm_hugepage_base " << base
                  << " is set, but hugepage-backed queues are only supported "
                     "on Linux";
#endif
}

bool EnsureHugePages(size_t needed, std::string_view root_dir) {
  const std::filesystem::path file =
      std::filesystem::path(root_dir) / "proc/sys/vm/nr_hugepages";
  const long current = ReadNrHugePages(file);
  if (current < 0) {
    return false;
  }
  if (static_cast<size_t>(current) >= needed) {
    return true;
  }
  WriteNrHugePages(file, static_cast<long>(needed));
  const long after = ReadNrHugePages(file);
  if (after >= 0 && static_cast<size_t>(after) >= needed) {
    return true;
  }
  // The kernel only partly satisfied the request; hand the pages back so
  // nothing stays reserved after starterd gives up.
  WriteNrHugePages(file, current);
  const long restored = ReadNrHugePages(file);
  ABSL_LOG(ERROR) << "Kernel granted only " << after << " of " << needed
                  << " requested huge pages (was " << current
                  << ", restored to " << restored << ")";
  return false;
}

Starter::Starter(const aos::Configuration *event_loop_config,
                 std::unique_ptr<CGroupManager> cgroup_manager)
    : config_msg_(event_loop_config),
      event_loop_(event_loop_config),
      status_sender_(event_loop_.MakeSender<aos::starter::Status>("/aos")),
      status_timer_(event_loop_.AddPhasedLoop(
          [this](int elapsed_cycles) {
            ServiceTimingReportFetcher(elapsed_cycles);
            SendStatus();
            status_count_ = 0;
          },
          std::chrono::milliseconds(1000))),
      cleanup_timer_(event_loop_.AddTimer([this] {
        event_loop_.Exit();
        ABSL_LOG(INFO) << "Starter event loop exit finished.";
      })),
      max_status_count_(
          event_loop_.GetChannel<aos::starter::Status>("/aos")->frequency() -
          1),
      timing_report_fetcher_(
          event_loop_.MakeFetcher<aos::timing::Report>("/aos")),
      cgroup_manager_(std::move(cgroup_manager)),
      shm_base_(absl::GetFlag(FLAGS_shm_base)),
      listener_(&event_loop_,
                [this](ipc_lib::SignalInfo signal) { OnSignal(signal); }),
      top_(&event_loop_, aos::util::Top::TrackThreadsMode::kDisabled,
           aos::util::Top::TrackPerThreadInfoMode::kEnabled) {
  event_loop_.SkipAosLog();

  cleanup_timer_->set_name("cleanup");

  if (!aos::configuration::MultiNode(config_msg_)) {
    event_loop_.MakeWatcher(
        "/aos",
        [this](const aos::starter::StarterRpc &cmd) { HandleStarterRpc(cmd); });
  } else {
    for (const aos::Node *node : aos::configuration::GetNodes(config_msg_)) {
      const Channel *channel = StarterRpcChannelForNode(config_msg_, node);
      ABSL_CHECK(channel != nullptr) << ": Failed to find channel /aos for "
                                     << StarterRpc::GetFullyQualifiedName()
                                     << " on " << node->name()->string_view();
      if (!aos::configuration::ChannelIsReadableOnNode(channel,
                                                       event_loop_.node())) {
        ABSL_LOG(INFO) << "StarterRpc channel "
                       << aos::configuration::StrippedChannelToString(channel)
                       << " is not readable on "
                       << event_loop_.node()->name()->string_view();
      } else {
        event_loop_.MakeWatcher(channel->name()->string_view(),
                                [this](const aos::starter::StarterRpc &cmd) {
                                  HandleStarterRpc(cmd);
                                });
      }
    }
  }

  // Catalogue all the applications for this node, so we can keep an eye on
  // them.
  if (config_msg_->has_applications()) {
    const flatbuffers::Vector<flatbuffers::Offset<aos::Application>>
        *applications = config_msg_->applications();

    if (aos::configuration::MultiNode(config_msg_)) {
      std::string_view current_node = event_loop_.node()->name()->string_view();
      for (const aos::Application *application : *applications) {
        ABSL_CHECK(application->has_nodes())
            << ": Missing nodes on " << aos::FlatbufferToJson(application);
        for (const flatbuffers::String *node : *application->nodes()) {
          if (node->string_view() == current_node) {
            AddApplication(application);
            break;
          }
        }
      }
    } else {
      for (const aos::Application *application : *applications) {
        AddApplication(application);
      }
    }
  }

  // Catalogue all the intranode channels for this node, and create
  // MemoryMappedQueues for each one to allocate the shared memory before
  // spawning any child process.
  if (config_msg_->has_channels()) {
    ABSL_LOG(INFO) << "Starting to initialize shared memory.";
    const aos::Node *this_node = event_loop_.node();
    std::vector<const aos::Channel *> channels_to_construct;
    for (const aos::Channel *channel : *config_msg_->channels()) {
      if (aos::configuration::ChannelIsReadableOnNode(channel, this_node)) {
        if (absl::GetFlag(FLAGS_queue_initialization_threads) == 0) {
          AddChannel(channel);
        } else {
          channels_to_construct.push_back(channel);
        }
      }
    }

    if (absl::GetFlag(FLAGS_queue_initialization_threads) != 0) {
      std::mutex pool_mutex;
      std::vector<std::thread> threads;
      threads.reserve(absl::GetFlag(FLAGS_queue_initialization_threads));
      for (size_t i = 0; i < absl::GetFlag(FLAGS_queue_initialization_threads);
           ++i) {
        threads.emplace_back([this, &pool_mutex, &channels_to_construct]() {
          while (true) {
            const aos::Channel *channel;
            {
              std::unique_lock<std::mutex> locker(pool_mutex);
              if (channels_to_construct.empty()) {
                return;
              }
              channel = channels_to_construct.back();
              channels_to_construct.pop_back();
            }
            AddChannel(channel);
          }
        });
      }
      for (size_t i = 0; i < absl::GetFlag(FLAGS_queue_initialization_threads);
           ++i) {
        threads[i].join();
      }
    }
    ABSL_LOG(INFO) << "Starting applications.";
  }
}

void Starter::HandleStarterRpc(const StarterRpc &command) {
  if (!command.has_command() || !command.has_name() || exiting_) {
    return;
  }

  ABSL_LOG(INFO) << "Received " << aos::FlatbufferToJson(&command);

  if (command.has_nodes()) {
    ABSL_CHECK(aos::configuration::MultiNode(config_msg_));
    bool relevant_to_this_node = false;
    for (const flatbuffers::String *node : *command.nodes()) {
      if (node->string_view() == event_loop_.node()->name()->string_view()) {
        relevant_to_this_node = true;
      }
    }
    if (!relevant_to_this_node) {
      return;
    }
  }
  // If not populated, restart regardless of node.

  auto search = applications_.find(command.name()->str());
  if (search != applications_.end()) {
    // If an applicatione exists by the given name, dispatch the command
    search->second.HandleCommand(command.command());
  }
}

void Starter::HandleStateChange() {
  std::set<pid_t> all_pids;
  for (const auto &pair : applications_) {
    if (pair.second.get_pid() > 0 &&
        pair.second.status() != aos::starter::State::STOPPED) {
      all_pids.insert(pair.second.get_pid());
    }
  }
  top_.set_track_pids(all_pids);

  if (status_count_ < max_status_count_) {
    SendStatus();
    ++status_count_;
  } else {
    ABSL_VLOG(1) << "That's enough " << status_count_ << " "
                 << max_status_count_;
  }
}

void Starter::Cleanup() {
  if (exiting_) {
    return;
  }
  exiting_ = true;
  for (auto &application : applications_) {
    application.second.Terminate();
  }
  for (auto iter = applications_.begin(); iter != applications_.end();) {
    if (iter->second.Terminated()) {
      iter = applications_.erase(iter);
    } else {
      ++iter;
    }
  }
  if (applications_.empty()) {
    event_loop_.Exit();
  } else {
    cleanup_timer_->Schedule(
        event_loop_.monotonic_now() +
        std::chrono::milliseconds(static_cast<int>(
            absl::GetFlag(FLAGS_starterd_shutdown_timeout) * 1000)));
  }
}

void Starter::OnSignal(ipc_lib::SignalInfo info) {
  if (info.ssi_signo == SIGCHLD) {
    // SIGCHLD messages can be collapsed if multiple are received, so all
    // applications must check their status.
    if (absl::GetFlag(FLAGS_enable_ftrace)) {
      ftrace_.FormatEvent("SIGCHLD");
      ftrace_.TurnOffOrDie();
    }

    for (auto iter = applications_.begin(); iter != applications_.end();) {
      if (iter->second.MaybeHandleSignal()) {
        iter = applications_.erase(iter);
      } else {
        ++iter;
      }
    }

    if (exiting_ && applications_.empty()) {
      event_loop_.Exit();
    }
  } else {
    ABSL_LOG(INFO) << "Received signal '" << strsignal(info.ssi_signo) << "'";

    if (std::find(kStarterDeath.begin(), kStarterDeath.end(), info.ssi_signo) !=
        kStarterDeath.end()) {
      ABSL_LOG(WARNING) << "Starter shutting down";
      Cleanup();
    }
  }
}

Application *Starter::AddApplication(const aos::Application *application) {
  // Extract user name from application configuration for cgroup v2
  // per-user intermediate cgroups.
  const std::string_view user_name =
      application->has_user() ? application->user()->string_view() : "";

  // Create the main cgroup for the application.
  std::unique_ptr<aos::starter::MemoryCGroup> main_cgroup =
      cgroup_manager_->MakeCGroup(application->name()->string_view(),
                                  user_name);

  // Create extra cgroups if specified in the application configuration.
  std::vector<std::unique_ptr<aos::starter::MemoryCGroup>> extra_cgroups;
  if (application->has_extra_cgroups()) {
    for (const CgroupConfiguration *cgroup_config :
         *application->extra_cgroups()) {
      std::unique_ptr<aos::starter::MemoryCGroup> cgroup =
          cgroup_manager_->MakeCGroup(cgroup_config->name()->string_view(),
                                      user_name);
      // With --nomemory_cgroups, there are no cgroups.
      if (cgroup) {
        extra_cgroups.push_back(std::move(cgroup));
      }
    }
    // Delegate ownership of the main cgroup and extra cgroups to the
    // user so that non-root child processes can manage their own cgroup
    // subtree. Only delegate if a user is specified.
    if (!user_name.empty()) {
      if (main_cgroup) {
        main_cgroup->Delegate(user_name);
      }
      for (auto &cgroup : extra_cgroups) {
        cgroup->Delegate(user_name);
      }
    }
  }

  auto [iter, success] = applications_.try_emplace(
      application->name()->str(), application, &event_loop_,
      [this]() { HandleStateChange(); }, std::move(main_cgroup),
      std::move(extra_cgroups));
  if (success) {
    // We should be catching and handling SIGCHLD correctly in the starter, so
    // don't leave in the crutch for polling for the child process status (this
    // is less about efficiency, and more about making sure bit rot doesn't
    // result in the signal handling breaking).
    iter->second.DisableChildDeathPolling();
    // Isolate each application in its own process group so that
    // DoStop signals reach all descendants, including grandchildren.
    iter->second.set_isolate_process_group(true);
    return &(iter->second);
  }
  return nullptr;
}

void Starter::Run() {
#ifdef AOS_ARCHITECTURE_arm_frc
  ABSL_PCHECK(setuid(0) == 0) << "Failed to change user to root";
#endif

  for (auto &application : applications_) {
    if (application.second.autostart()) {
      application.second.Start();
    }
  }

#if SYSTEMD_AVAILABLE
  if (absl::GetFlag(FLAGS_systemd_watchdog)) {
    aos::TimerHandler *timer =
        event_loop_.AddTimer([]() { sd_notify(0, "WATCHDOG=1"); });
    event_loop_.OnRun([this, timer]() {
      sd_notify(0, "READY=1");
      timer->Schedule(event_loop_.monotonic_now(), std::chrono::seconds(1));
    });
  }
#endif

  event_loop_.Run();
#if SYSTEMD_AVAILABLE
  if (absl::GetFlag(FLAGS_systemd_watchdog)) {
    sd_notify(0, "Stopping=1");
  }
#endif
}

void Starter::ServiceTimingReportFetcher(int elapsed_cycles) {
  // If there is any chance that it has been longer than one cycle since we last
  // serviced the fetcher, call Fetch(). This reduces the chances that the
  // fetcher falls behind when the system is under heavy load. Dropping a few
  // timing report messages when the system is under stress is fine.
  if (timing_report_fetcher_.get() == nullptr || elapsed_cycles > 1) {
    timing_report_fetcher_.Fetch();
  }
  while (timing_report_fetcher_.FetchNext()) {
    for (auto &application : applications_) {
      application.second.ObserveTimingReport(
          timing_report_fetcher_.context().monotonic_event_time,
          timing_report_fetcher_.get());
    }
  }
}

void Starter::SendStatus() {
  aos::Sender<aos::starter::Status>::Builder builder =
      status_sender_.MakeBuilder();

  std::vector<flatbuffers::Offset<aos::starter::ApplicationStatus>> statuses;

  for (auto &application : applications_) {
    statuses.push_back(application.second.PopulateStatus(builder.fbb(), &top_));
  }

  auto statuses_fbs = builder.fbb()->CreateVector(statuses);

  aos::starter::Status::Builder status_builder(*builder.fbb());
  status_builder.add_statuses(statuses_fbs);
  builder.CheckOk(builder.Send(status_builder.Finish()));
}

void Starter::AddChannel(const aos::Channel *channel) {
  ABSL_CHECK(channel != nullptr);
  std::unique_ptr<aos::ipc_lib::MemoryMappedQueue> queue =
      std::make_unique<aos::ipc_lib::MemoryMappedQueue>(
          shm_base_,
          static_cast<std::filesystem::perms>(absl::GetFlag(FLAGS_permissions)),
          event_loop_.configuration(), channel);

  {
    std::unique_lock<std::mutex> locker(queue_mutex_);
    shm_queues_.emplace_back(std::move(queue));
  }
  ABSL_VLOG(1) << "Created MemoryMappedQueue for "
               << aos::configuration::StrippedChannelToString(channel)
               << " under " << shm_base_;
}

}  // namespace aos::starter
