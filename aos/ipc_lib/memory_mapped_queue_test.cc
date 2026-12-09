#include "aos/ipc_lib/memory_mapped_queue.h"

#if defined(__APPLE__)
#include <unistd.h>
#endif

#include <chrono>
#include <filesystem>
#include <ostream>
#include <string>
#include <string_view>
#include <vector>

#include "absl/strings/str_cat.h"
#include "gtest/gtest.h"

#include "aos/configuration.h"
#include "aos/ipc_lib/lockless_queue.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/testing/tmpdir.h"

namespace aos::ipc_lib::testing {
namespace {

constexpr std::filesystem::perms kPermissions =
    static_cast<std::filesystem::perms>(0770);

struct QueueBases {
  std::string shm_base;
  // If set, every queue is backed by huge pages under here.
  std::string hugepage_base;
};

void PrintTo(const QueueBases &bases, std::ostream *os) {
  *os << bases.shm_base;
  if (!bases.hugepage_base.empty()) {
    *os << " with huge pages in " << bases.hugepage_base;
  }
}

// The config for the test, with the channels in channels_json.
FlatbufferDetachedBuffer<Configuration> MakeConfig(
    const QueueBases &bases, std::string_view channels_json) {
  std::string hugepage_fields;
  if (!bases.hugepage_base.empty()) {
    hugepage_fields =
        absl::StrCat(R"("shm_hugepage_base": ")", bases.hugepage_base,
                     R"(", "shm_hugepage_threshold": 0, )");
  }
  return configuration::MergeConfiguration(
      FlatbufferDetachedBuffer<Configuration>(
          JsonToFlatbuffer<Configuration>(absl::StrCat(
              "{", hugepage_fields, R"("channels": [)", channels_json, "]}"))));
}

constexpr std::string_view kTestChannel =
    R"({ "name": "/test", "type": "aos.TestMessage", "frequency": 10,
      "max_size": 64 })";
constexpr std::string_view kOtherChannel =
    R"({ "name": "/other", "type": "aos.TestMessage", "frequency": 10,
      "max_size": 64 })";

// Runs with each kind of --shm_base the backend treats differently.
class MemoryMappedQueueTest : public ::testing::TestWithParam<QueueBases> {
 protected:
  MemoryMappedQueueTest()
      : config_(MakeConfig(GetParam(),
                           absl::StrCat(kTestChannel, ", ", kOtherChannel))),
        shm_base_(GetParam().shm_base) {
#if defined(__linux__)
    // The test can't count on a hugetlbfs mount.
    AllowHugePagesOffHugetlbfsForTesting(!GetParam().hugepage_base.empty());
#endif
    UnlinkQueues(shm_base_, &config_.message());
  }

  ~MemoryMappedQueueTest() override {
    UnlinkQueues(shm_base_, &config_.message());
#if defined(__linux__)
    AllowHugePagesOffHugetlbfsForTesting(false);
#endif
  }

  const Channel *channel(const char *name) const {
    return configuration::GetChannel(&config_.message(), name,
                                     "aos.TestMessage", "", nullptr);
  }

  // Puts one message in the queue behind `channel`.
  void SendOn(const Channel *channel) {
    MemoryMappedQueue queue(shm_base_, kPermissions, &config_.message(),
                            channel);
    std::optional<LocklessQueueSender> sender =
        LocklessQueueSender::Make(queue.queue(), std::chrono::seconds(2));
    ASSERT_TRUE(sender.has_value());
    const char data[] = "hello";
    monotonic_clock::time_point monotonic_sent_time;
    realtime_clock::time_point realtime_sent_time;
    uint32_t queue_index;
    ASSERT_EQ(sender->Send(data, sizeof(data), monotonic_clock::min_time,
                           realtime_clock::min_time, monotonic_clock::min_time,
                           0xffffffffu, UUID::Zero(), &monotonic_sent_time,
                           &realtime_sent_time, &queue_index),
              LocklessQueueSender::Result::GOOD);
  }

  // Whether the queue behind `channel` holds anything.
  bool HasMessage(const Channel *channel) {
    MemoryMappedQueue queue(shm_base_, kPermissions, &config_.message(),
                            channel);
    return LocklessQueueReader(queue.queue()).LatestIndex().valid();
  }

  const FlatbufferDetachedBuffer<Configuration> config_;
  const std::string shm_base_;
};

// A message outlives the queue that sent it.
TEST_P(MemoryMappedQueueTest, MessagesPersist) {
  SendOn(channel("/test"));
  EXPECT_TRUE(HasMessage(channel("/test")));
  EXPECT_FALSE(HasMessage(channel("/other")));
}

// UnlinkQueues() empties the queues of the channels in the config it's given,
// and leaves the rest alone.
TEST_P(MemoryMappedQueueTest, UnlinkQueues) {
  SendOn(channel("/test"));
  SendOn(channel("/other"));

  const FlatbufferDetachedBuffer<Configuration> test_only =
      MakeConfig(GetParam(), kTestChannel);
  UnlinkQueues(shm_base_, &test_only.message());

  EXPECT_FALSE(HasMessage(channel("/test")));
  EXPECT_TRUE(HasMessage(channel("/other")));
}

std::vector<QueueBases> AllQueueBases() {
  std::vector<QueueBases> result = {
      {.shm_base = aos::testing::TestTmpDir() + "/memory_mapped_queue_test",
       .hugepage_base = ""}};
#if defined(__APPLE__)
  // macOS keeps these in the POSIX shared memory namespace instead of in
  // files.  Everywhere else they're files like the one above, and tests
  // shouldn't write to the real /dev/shm.
  result.push_back(
      {.shm_base = absl::StrCat("/dev/shm/memory_mapped_queue_test_", getpid()),
       .hugepage_base = ""});
#endif
#if defined(__linux__)
  // Only Linux supports huge pages.
  result.push_back(
      {.shm_base = aos::testing::TestTmpDir() + "/memory_mapped_queue_test_shm",
       .hugepage_base =
           aos::testing::TestTmpDir() + "/memory_mapped_queue_test_huge"});
#endif
  return result;
}

INSTANTIATE_TEST_SUITE_P(QueueBases, MemoryMappedQueueTest,
                         ::testing::ValuesIn(AllQueueBases()));

}  // namespace
}  // namespace aos::ipc_lib::testing
