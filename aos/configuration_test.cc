#include "aos/configuration.h"

#include <set>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/strip.h"
#include "flatbuffers/reflection.h"
#include "gmock/gmock.h"
#include "gtest/gtest.h"

#include "aos/configuration_static.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/realtime.h"
#include "aos/testing/flatbuffer_eq.h"
#include "aos/testing/path.h"
#include "aos/testing/ping_pong/ping_generated.h"
#include "aos/testing/test_logging.h"
#include "aos/util/file.h"

namespace aos::configuration::testing {

using aos::testing::ArtifactPath;
namespace chrono = std::chrono;

class ConfigurationTest : public ::testing::Test {
 public:
  ConfigurationTest() { ::aos::testing::EnableTestLogging(); }
};

typedef ConfigurationTest ConfigurationDeathTest;

// *the* expected location for all working tests.
aos::FlatbufferDetachedBuffer<Channel> ExpectedLocation() {
  return JsonToFlatbuffer<Channel>(
      "{ \"name\": \"/foo\", \"type\": \".aos.bar\", \"max_size\": 5 }");
}

// And for multinode setups
aos::FlatbufferDetachedBuffer<Channel> ExpectedMultinodeLocation() {
  return JsonToFlatbuffer<Channel>(
      "{ \"name\": \"/foo\", \"type\": \".aos.bar\", \"max_size\": 5, "
      "\"source_node\": \"pi1\" }");
}

// Tests that we can read and merge a configuration.
TEST_F(ConfigurationTest, ConfigMerge) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));
  ABSL_LOG(INFO) << "Read: " << FlatbufferToJson(config, {.multi_line = true});

  EXPECT_EQ(absl::StripSuffix(util::ReadFileToStringOrDie(
                                  ArtifactPath("aos/testdata/expected.json")),
                              "\n"),
            FlatbufferToJson(config, {.multi_line = true}));
}

// Tests that merging keeps the shm huge page settings, and that a later
// configuration overrides them.
TEST_F(ConfigurationTest, MergeKeepsShmHugePageSettings) {
  const FlatbufferDetachedBuffer<Configuration> config =
      MergeConfiguration(FlatbufferDetachedBuffer<Configuration>(
          JsonToFlatbuffer<Configuration>(R"json({
  "channels": [ { "name": "/foo", "type": ".aos.bar", "max_size": 5 } ],
  "shm_hugepage_base": "/dev/hugepages/aos",
  "shm_hugepage_threshold": 1234
})json")));
  ASSERT_TRUE(config.message().has_shm_hugepage_base());
  EXPECT_EQ(config.message().shm_hugepage_base()->string_view(),
            "/dev/hugepages/aos");
  EXPECT_EQ(config.message().shm_hugepage_threshold(), 1234u);

  const FlatbufferDetachedBuffer<Configuration> merged = MergeWithConfig(
      &config.message(), R"json({ "shm_hugepage_threshold": 5678 })json");
  EXPECT_EQ(merged.message().shm_hugepage_base()->string_view(),
            "/dev/hugepages/aos");
  EXPECT_EQ(merged.message().shm_hugepage_threshold(), 5678u);
}

// Tests that imports of the form @repo//package:file.json are resolved using
// the provided repository roots, and that relative imports inside the imported
// file are still relative to it.
TEST_F(ConfigurationTest, RepositoryImport) {
  const std::string config1 = ArtifactPath("aos/testdata/config1.json");
  const RepositoryRoots repository_roots{
      .current = ".",
      .repositories = {{"aos", std::string(absl::StripSuffix(
                                   config1, "/aos/testdata/config1.json"))}}};
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/repository_import.json"), {},
                 repository_roots);

  EXPECT_EQ(absl::StripSuffix(util::ReadFileToStringOrDie(
                                  ArtifactPath("aos/testdata/expected.json")),
                              "\n"),
            FlatbufferToJson(config, {.multi_line = true}));
}

// Tests that imports of the form //package:file.json are resolved relative to
// the repository the top level config is in.
TEST_F(ConfigurationTest, LabelImport) {
  const std::string config1 = ArtifactPath("aos/testdata/config1.json");
  const RepositoryRoots repository_roots{
      .current =
          std::string(absl::StripSuffix(config1, "/aos/testdata/config1.json")),
      .repositories = {}};
  FlatbufferDetachedBuffer<Configuration> config = ReadConfig(
      ArtifactPath("aos/testdata/label_import.json"), {}, repository_roots);

  EXPECT_EQ(absl::StripSuffix(util::ReadFileToStringOrDie(
                                  ArtifactPath("aos/testdata/expected.json")),
                              "\n"),
            FlatbufferToJson(config, {.multi_line = true}));
}

// Tests that a //package:file.json import inside a file imported from another
// repository resolves within that repository, not the top level one.
TEST_F(ConfigurationTest, NestedLabelImport) {
  const std::string config1 = ArtifactPath("aos/testdata/config1.json");
  const std::string root(
      absl::StripSuffix(config1, "/aos/testdata/config1.json"));
  const RepositoryRoots repository_roots{
      .current = root,
      .repositories = {{"other", root + "/aos/testdata/other_repo"}}};
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/nested_repository_import.json"), {},
                 repository_roots);

  ASSERT_EQ(config.message().channels()->size(), 1u);
  EXPECT_EQ(config.message().channels()->Get(0)->name()->string_view(),
            "/other");
}

// Tests that an import from an unknown repository fails cleanly.
TEST_F(ConfigurationTest, UnknownRepositoryImport) {
  EXPECT_FALSE(
      MaybeReadConfig(ArtifactPath("aos/testdata/repository_import.json"))
          .has_value());
}

// Tests that malformed label imports fail cleanly.
TEST_F(ConfigurationTest, MalformedLabelImport) {
  // //package/file.json names a package, not a file.
  EXPECT_FALSE(
      MaybeReadConfig(ArtifactPath("aos/testdata/label_import_no_colon.json"))
          .has_value());
  // @repo without // isn't a label.
  EXPECT_FALSE(
      MaybeReadConfig(ArtifactPath("aos/testdata/label_import_no_slashes.json"))
          .has_value());
  // A single / after @repo isn't a label either.
  EXPECT_FALSE(MaybeReadConfig(
                   ArtifactPath("aos/testdata/label_import_single_slash.json"))
                   .has_value());
}

// Tests that aos_config resolves @aos//... imports when flattening.
TEST_F(ConfigurationTest, FlattenedRepositoryImport) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/repository_import_config.json"));
  EXPECT_FALSE(config.message().has_imports());
}

// Tests that aos_config resolves //... imports when flattening.
TEST_F(ConfigurationTest, FlattenedLabelImport) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/label_import_config.json"));
  EXPECT_FALSE(config.message().has_imports());
}

// Tests that we can get back a ChannelIndex.
TEST_F(ConfigurationTest, ChannelIndex) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));

  EXPECT_EQ(
      ChannelIndex(&config.message(), config.message().channels()->Get(1u)),
      1u);
}

// Tests that we can extract a Channel object based on the fully specified name.
TEST_F(ConfigurationTest, GetFullySpecifiedChannel) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));

  EXPECT_EQ(config.message().channels()->Get(1u),
            GetFullySpecifiedChannel(&config.message(), "/foo2", ".aos.bar"));
}

// Tests that we can read and merge a multinode configuration.
TEST_F(ConfigurationTest, ConfigMergeMultinode) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1_multinode.json"));
  ABSL_LOG(INFO) << "Read: " << FlatbufferToJson(config, {.multi_line = true});

  EXPECT_EQ(std::string(absl::StripSuffix(
                util::ReadFileToStringOrDie(
                    ArtifactPath("aos/testdata/expected_multinode.json")),
                "\n")),
            FlatbufferToJson(config, {.multi_line = true}));
}

// Tests that we sort the entries in a config so we can look entries up.
TEST_F(ConfigurationTest, UnsortedConfig) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/backwards.json"));

  ABSL_LOG(INFO) << "Read: " << FlatbufferToJson(config, {.multi_line = true});

  EXPECT_EQ(FlatbufferToJson(GetChannel(config, "/frc/robot_state",
                                        "frc.RobotState", "app1", nullptr)),
            "{ \"name\": \"/frc/robot_state\", \"type\": \"frc.RobotState\", "
            "\"max_size\": 5 }");
}

// Tests that we die when a file is imported twice.
TEST_F(ConfigurationDeathTest, DuplicateFile) {
  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config =
            ReadConfig(ArtifactPath("aos/testdata/config1_bad.json"));
      },
      "aos/testdata/config1_bad.json");
}

// Tests that we die when we give an invalid path.
TEST_F(ConfigurationDeathTest, NonexistentFile) {
  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config =
            ReadConfig("nonexistent/config.json");
      },
      "above error");
}

// Tests that we return std::nullopt when we give an invalid path.
TEST_F(ConfigurationTest, NonexistentFileOptional) {
  std::optional<FlatbufferDetachedBuffer<Configuration>> config =
      MaybeReadConfig("nonexistent/config.json");
  EXPECT_FALSE(config.has_value());
}

// Tests that we reject invalid channel names.  This means any channels with //
// in their name, a trailing /, or regex characters.
TEST_F(ConfigurationDeathTest, InvalidChannelName) {
  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config =
            ReadConfig(ArtifactPath("aos/testdata/invalid_channel_name1.json"));
      },
      "Channel names can't end with '/'");
  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config =
            ReadConfig(ArtifactPath("aos/testdata/invalid_channel_name2.json"));
      },
      "Invalid channel name");
  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config =
            ReadConfig(ArtifactPath("aos/testdata/invalid_channel_name3.json"));
        ABSL_LOG(FATAL) << "Foo";
      },
      "Invalid channel name");
  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config =
            ReadConfig(ArtifactPath("aos/testdata/invalid_channel_name4.json"));
        ABSL_LOG(FATAL) << "Foo";
      },
      "Channel names must start with '/'");
}

// Tests that we can modify a config with a json snippet.
TEST_F(ConfigurationTest, MergeWithConfig) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));
  ABSL_LOG(INFO) << "Read: " << FlatbufferToJson(config, {.multi_line = true});

  FlatbufferDetachedBuffer<Configuration> updated_config =
      MergeWithConfig(&config.message(),
                      R"channel({
  "channels": [
    {
      "name": "/foo",
      "type": ".aos.bar",
      "max_size": 100
    }
  ]
})channel");

  EXPECT_EQ(absl::StripSuffix(util::ReadFileToStringOrDie(ArtifactPath(
                                  "aos/testdata/expected_merge_with.json")),
                              "\n"),
            FlatbufferToJson(updated_config, {.multi_line = true}));
}

// Tests that MergeConfiguration uses the latest Schema provided on any given
// channel type.
TEST_F(ConfigurationTest, MergeConfigurationKeepsNewestSchema) {
  FlatbufferDetachedBuffer<Configuration> updated_config =
      MergeConfiguration(aos::FlatbufferDetachedBuffer<Configuration>(
          aos::JsonToFlatbuffer<Configuration>(R"json({
  "channels": [
    {
      "name": "/foo",
      "type": ".aos.bar",
      "max_size": 100,
      "schema": {
        "root_table": { "name": ".aos.bar" },
        "file_ident": "Old"
      }
    },
    {
      "name": "/bar",
      "type": ".aos.bar",
      "max_size": 100,
      "schema": {
        "root_table": { "name": ".aos.bar" },
        "file_ident": "New"
      }
    }
  ]
})json")));

  EXPECT_EQ(
      R"json({
 "channels": [
  {
   "name": "/bar",
   "type": ".aos.bar",
   "max_size": 100,
   "schema": {
    "file_ident": "New",
    "root_table": {
     "name": ".aos.bar"
    }
   }
  },
  {
   "name": "/foo",
   "type": ".aos.bar",
   "max_size": 100,
   "schema": {
    "file_ident": "New",
    "root_table": {
     "name": ".aos.bar"
    }
   }
  }
 ]
})json",
      FlatbufferToJson(updated_config, {.multi_line = true}));
}

// Tests that when we add schemas to a configuration that they override the
// existing schemas.
TEST_F(ConfigurationTest, AddSchemasKeepsNewestSchema) {
  FlatbufferDetachedBuffer<Configuration> updated_config = MergeConfiguration(
      aos::FlatbufferDetachedBuffer<Configuration>(
          aos::JsonToFlatbuffer<Configuration>(R"json({
  "channels": [
    {
      "name": "/foo",
      "type": ".aos.bar",
      "max_size": 100,
      "schema": {
        "root_table": { "name": ".aos.bar" },
        "file_ident": "Old"
      }
    }
  ]
})json")),
      {aos::FlatbufferVector<reflection::Schema>(
          aos::FlatbufferDetachedBuffer<reflection::Schema>(
              aos::JsonToFlatbuffer<reflection::Schema>(R"json({
  "root_table": { "name": ".aos.bar" },
  "file_ident": "New"
})json")))});

  EXPECT_EQ(
      R"json({
 "channels": [
  {
   "name": "/foo",
   "type": ".aos.bar",
   "max_size": 100,
   "schema": {
    "file_ident": "New",
    "root_table": {
     "name": ".aos.bar"
    }
   }
  }
 ]
})json",
      FlatbufferToJson(updated_config, {.multi_line = true}));
}

// Tests that MergeConfiguration uses the latest priority and cpu_affinity
// values provided on any given channel type.
TEST_F(ConfigurationTest, MergeConfigurationKeepsNewestPriorities) {
  FlatbufferDetachedBuffer<Configuration> updated_config =
      MergeConfiguration(aos::FlatbufferDetachedBuffer<Configuration>(
          aos::JsonToFlatbuffer<Configuration>(R"json({
  "applications": [
    {
      "name": "app",
      "cpu_affinity": [0, 1, 2, 3],
      "priority": 5,
      "scheduling_policy": "SCHEDULER_OTHER"
    },
    {
      "name": "app",
      "cpu_affinity": [0],
      "priority": 30,
      "scheduling_policy": "SCHEDULER_FIFO"
    }
  ]
})json")));

  EXPECT_EQ(
      R"json({
 "channels": [
  
 ],
 "applications": [
  {
   "name": "app",
   "cpu_affinity": [
    0
   ],
   "scheduling_policy": "SCHEDULER_FIFO",
   "priority": 30
  }
 ]
})json",
      FlatbufferToJson(updated_config, {.multi_line = true}));
}

// Tests that a channel's tags merge as a sorted, deduplicated union.
TEST_F(ConfigurationTest, MergeConfigurationSortsChannelTags) {
  FlatbufferDetachedBuffer<Configuration> updated_config =
      MergeConfiguration(aos::FlatbufferDetachedBuffer<Configuration>(
          aos::JsonToFlatbuffer<Configuration>(R"json({
  "channels": [
    {
      "name": "/foo",
      "type": "aos.bar",
      "tags": ["zebra", "apple"]
    },
    {
      "name": "/foo",
      "type": "aos.bar",
      "tags": ["mango", "apple"]
    }
  ]
})json")));

  // Union of both, sorted, with the duplicate "apple" appearing once -- so the
  // result does not depend on which config declared what, or in what order.
  EXPECT_EQ(
      R"json({
 "channels": [
  {
   "name": "/foo",
   "type": "aos.bar",
   "tags": [
    "apple",
    "mango",
    "zebra"
   ]
  }
 ]
})json",
      FlatbufferToJson(updated_config, {.multi_line = true}));
}

// Tests that ChannelHasTag finds tags, and is unbothered by channels and tags
// that are not there.
TEST_F(ConfigurationTest, ChannelHasTag) {
  FlatbufferDetachedBuffer<Configuration> config =
      MergeConfiguration(aos::FlatbufferDetachedBuffer<Configuration>(
          aos::JsonToFlatbuffer<Configuration>(R"json({
  "channels": [
    {
      "name": "/tagged",
      "type": "aos.bar",
      "tags": ["nt:publish"]
    },
    {
      "name": "/untagged",
      "type": "aos.bar"
    }
  ]
})json")));

  const Channel *const tagged = config.message().channels()->Get(0);
  const Channel *const untagged = config.message().channels()->Get(1);
  ASSERT_EQ(tagged->name()->string_view(), "/tagged");
  ASSERT_EQ(untagged->name()->string_view(), "/untagged");

  EXPECT_TRUE(ChannelHasTag(tagged, "nt:publish"));
  EXPECT_FALSE(ChannelHasTag(tagged, "nt:subscribe"));
  // A prefix of a real tag is not a match.
  EXPECT_FALSE(ChannelHasTag(tagged, "nt:"));
  EXPECT_FALSE(ChannelHasTag(untagged, "nt:publish"));
  // Unlike NodeHasTag(), a missing channel has no tags rather than all of them.
  EXPECT_FALSE(ChannelHasTag(nullptr, "nt:publish"));
}

// Tests that MergeConfiguration overwrites the list of threads.
TEST_F(ConfigurationTest, MergeConfigurationOverwritesThreads) {
  FlatbufferDetachedBuffer<Configuration> updated_config =
      MergeConfiguration(aos::FlatbufferDetachedBuffer<Configuration>(
          aos::JsonToFlatbuffer<Configuration>(R"json({
  "applications": [
    {
      "name": "app",
      "threads": [
        {
          "name": "thread1",
          "cpu_affinity": [0],
          "priority": 30,
          "scheduling_policy": "SCHEDULER_FIFO"
        },
        {
          "name": "thread2",
          "cpu_affinity": [1],
          "priority": 40,
          "scheduling_policy": "SCHEDULER_RR"
        }
      ]
    },
    {
      "name": "app",
      "threads": [
        {
          "name": "thread1",
          "cpu_affinity": [1, 2],
          "priority": 30,
          "scheduling_policy": "SCHEDULER_RR"
        },
        {
          "name": "thread3",
          "cpu_affinity": [3],
          "priority": 50,
          "scheduling_policy": "SCHEDULER_RR"
        }
      ]
    }
  ]
})json")));

  EXPECT_EQ(
      R"json({
 "channels": [
  
 ],
 "applications": [
  {
   "name": "app",
   "threads": [
    {
     "name": "thread1",
     "cpu_affinity": [
      1,
      2
     ],
     "scheduling_policy": "SCHEDULER_RR",
     "priority": 30
    },
    {
     "name": "thread3",
     "cpu_affinity": [
      3
     ],
     "scheduling_policy": "SCHEDULER_RR",
     "priority": 50
    }
   ]
  }
 ]
})json",
      FlatbufferToJson(updated_config, {.multi_line = true}));
}

// Tests that MergeConfiguration overwrites the list of extra_cgroups.
TEST_F(ConfigurationTest, MergeConfigurationOverwritesExtraCgroups) {
  FlatbufferDetachedBuffer<Configuration> updated_config =
      MergeConfiguration(aos::FlatbufferDetachedBuffer<Configuration>(
          aos::JsonToFlatbuffer<Configuration>(R"json({
  "applications": [
    {
      "name": "app",
      "extra_cgroups": [
        {
          "name": "digest"
        },
        {
          "name": "cache"
        }
      ]
    },
    {
      "name": "app",
      "extra_cgroups": [
        {
          "name": "memory_limit"
        }
      ]
    }
  ]
})json")));

  EXPECT_EQ(
      R"json({
 "channels": [
  
 ],
 "applications": [
  {
   "name": "app",
   "extra_cgroups": [
    {
     "name": "memory_limit"
    }
   ]
  }
 ]
})json",
      FlatbufferToJson(updated_config, {.multi_line = true}));
}

// Tests that we can modify a config with a static flatbuffer.
TEST_F(ConfigurationTest, MergeWithConfigFromStatic) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));
  ABSL_VLOG(1) << "Read: " << FlatbufferToJson(config, {.multi_line = true});

  fbs::Builder<ConfigurationStatic> config_addition_builder;
  ConfigurationStatic *config_addition = config_addition_builder.get();
  {
    fbs::Vector<aos::ChannelStatic, 0, false> *channels_addition =
        config_addition->add_channels();
    ASSERT_TRUE(channels_addition != nullptr);
    ASSERT_TRUE(channels_addition->reserve(1));
    ChannelStatic *channel_override = channels_addition->emplace_back();
    ASSERT_TRUE(channel_override != nullptr);

    fbs::String<0> *name = channel_override->add_name();
    ASSERT_TRUE(name != nullptr);
    ASSERT_TRUE(name->reserve(10));
    name->SetString("/foo");

    fbs::String<0> *type = channel_override->add_type();
    ASSERT_TRUE(type != nullptr);
    ASSERT_TRUE(type->reserve(10));
    type->SetString(".aos.bar");

    channel_override->set_max_size(100);
  }

  FlatbufferDetachedBuffer<Configuration> updated_config =
      MergeWithConfig(&config.message(), config_addition->AsFlatbuffer());

  EXPECT_EQ(absl::StripSuffix(util::ReadFileToStringOrDie(ArtifactPath(
                                  "aos/testdata/expected_merge_with.json")),
                              "\n"),
            FlatbufferToJson(updated_config, {.multi_line = true}));
}

// Tests that we can properly strip the schemas from the channels.
TEST_F(ConfigurationTest, StripConfiguration) {
  FlatbufferDetachedBuffer<Configuration> original_config =
      ReadConfig(ArtifactPath("aos/testing/ping_pong/pingpong_config.json"));
  ASSERT_TRUE(original_config.message().has_channels());
  for (const Channel *channel : *original_config.message().channels()) {
    EXPECT_TRUE(channel->has_schema());
  }

  FlatbufferDetachedBuffer<Configuration> stripped_config =
      StripConfiguration(&original_config.message());
  ASSERT_TRUE(stripped_config.message().has_channels());
  for (const Channel *channel : *stripped_config.message().channels()) {
    EXPECT_FALSE(channel->has_schema());
  }
}

// Tests that we can lookup a location, complete with maps, from a merged
// config.
TEST_F(ConfigurationTest, GetChannel) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));

  // Test a basic lookup first.
  EXPECT_THAT(GetChannel(config, "/foo", ".aos.bar", "app1", nullptr),
              aos::testing::FlatbufferEq(ExpectedLocation()));

  // Test that an invalid name results in nullptr back.
  EXPECT_EQ(GetChannel(config, "/invalid_name", ".aos.bar", "app1", nullptr),
            nullptr);

  // Tests that a root map/rename works. And that they get processed from the
  // bottom up.
  EXPECT_THAT(GetChannel(config, "/batman", ".aos.bar", "app1", nullptr),
              aos::testing::FlatbufferEq(ExpectedLocation()));

  // And then test that an application specific map/rename works.
  EXPECT_THAT(GetChannel(config, "/bar", ".aos.bar", "app1", nullptr),
              aos::testing::FlatbufferEq(ExpectedLocation()));
  EXPECT_THAT(GetChannel(config, "/baz", ".aos.bar", "app2", nullptr),
              aos::testing::FlatbufferEq(ExpectedLocation()));

  // And then test that an invalid application name gets properly ignored.
  EXPECT_THAT(GetChannel(config, "/foo", ".aos.bar", "app3", nullptr),
              aos::testing::FlatbufferEq(ExpectedLocation()));
}

// Tests that we can do reverse-lookups of channel names.
TEST_F(ConfigurationTest, GetChannelAliases) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));

  // Test a basic lookup first.
  EXPECT_THAT(
      GetChannelAliases(&config.message(), "/foo", ".aos.bar", "app1", nullptr),
      ::testing::UnorderedElementsAre("/foo", "/batman", "/bar"));
  EXPECT_THAT(
      GetChannelAliases(&config.message(), "/bar", ".aos.bar", "app1", nullptr),
      ::testing::UnorderedElementsAre("/batman", "/bar"));
  EXPECT_THAT(GetChannelAliases(&config.message(), "/batman", ".aos.bar",
                                "app1", nullptr),
              ::testing::UnorderedElementsAre("/batman"));
  // /bar (deliberately) does not get included because of the ordering in the
  // map.
  EXPECT_THAT(
      GetChannelAliases(&config.message(), "/foo", ".aos.bar", "", nullptr),
      ::testing::UnorderedElementsAre("/foo", "/batman"));
  EXPECT_THAT(
      GetChannelAliases(&config.message(), "/foo", ".aos.bar", "app2", nullptr),
      ::testing::UnorderedElementsAre("/foo", "/batman", "/baz"));
}

// Tests that we can lookup a location with node specific maps.
TEST_F(ConfigurationTest, GetChannelMultinode) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
  const Node *pi1 = GetNode(&config.message(), "pi1");
  const Node *pi2 = GetNode(&config.message(), "pi2");

  // Test a basic lookup first.
  EXPECT_THAT(GetChannel(config, "/foo", ".aos.bar", "app1", pi1),
              aos::testing::FlatbufferEq(ExpectedMultinodeLocation()));
  EXPECT_THAT(GetChannel(config, "/foo", ".aos.bar", "app1", pi2),
              aos::testing::FlatbufferEq(ExpectedMultinodeLocation()));

  // Tests that a root map/rename works with a node specific map.
  EXPECT_THAT(GetChannel(config, "/batman", ".aos.bar", "app1", pi1),
              aos::testing::FlatbufferEq(ExpectedMultinodeLocation()));

  // Tests that node specific maps get ignored
  EXPECT_EQ(GetChannel(config, "/batman", ".aos.bar", "", nullptr), nullptr);

  // Tests that a root map/rename fails with a node specific map for the wrong
  // node.
  EXPECT_EQ(GetChannel(config, "/batman", ".aos.bar", "app1", pi2), nullptr);

  // And then test that an application specific map/rename works.
  EXPECT_THAT(GetChannel(config, "/batman2", ".aos.bar", "app1", pi1),
              aos::testing::FlatbufferEq(ExpectedMultinodeLocation()));
  EXPECT_THAT(GetChannel(config, "/batman3", ".aos.bar", "app1", pi1),
              aos::testing::FlatbufferEq(ExpectedMultinodeLocation()));

  // And then that it fails when the node changes.
  EXPECT_EQ(GetChannel(config, "/batman3", ".aos.bar", "app1", pi2), nullptr);
}

// Tests that reverse channel lookup on a multi-node config (including with
// wildcards) works.
TEST_F(ConfigurationTest, GetChannelAliasesMultinode) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));

  const Node *pi1 = GetNode(&config.message(), "pi1");
  const Node *pi2 = GetNode(&config.message(), "pi2");

  EXPECT_THAT(
      GetChannelAliases(&config.message(), "/foo", ".aos.bar", "app1", pi1),
      ::testing::UnorderedElementsAre("/foo", "/batman", "/batman2", "/batman3",
                                      "/magic/string"));

  EXPECT_THAT(
      GetChannelAliases(&config.message(), "/foo", ".aos.bar", "", pi1),
      ::testing::UnorderedElementsAre("/foo", "/batman", "/magic/string"));

  EXPECT_TRUE(GetChannelAliases(&config.message(), "/foo", ".aos.baz", "", pi1)
                  .empty());

  EXPECT_THAT(
      GetChannelAliases(&config.message(), "/foo/testing", ".aos.bar", "", pi1),
      ::testing::UnorderedElementsAre("/foo/testing", "/magic/string/testing"));

  EXPECT_THAT(
      GetChannelAliases(&config.message(), "/foo/testing", ".aos.bar", "app1",
                        pi2),
      ::testing::UnorderedElementsAre("/foo/testing", "/magic/string/testing"));

  // The second map in the config (/aos -> /aos/second) always takes precedence
  // over the first one (/aos -> /aos/first), so this shouldn't have "/aos" as
  // an alias.
  EXPECT_THAT(
      GetChannelAliases(&config.message(), "/aos/first", ".aos.test", "", pi1),
      ::testing::UnorderedElementsAre("/aos/first"));

  EXPECT_THAT(
      GetChannelAliases(&config.message(), "/aos/second", ".aos.test", "", pi1),
      ::testing::UnorderedElementsAre("/aos/second", "/aos"));
}

// Tests that we can lookup a location with type specific maps.
TEST_F(ConfigurationTest, GetChannelTypedMultinode) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
  const Node *pi1 = GetNode(&config.message(), "pi1");

  // Test a basic lookup first.
  EXPECT_THAT(GetChannel(config, "/batman", ".aos.bar", "app1", pi1),
              aos::testing::FlatbufferEq(ExpectedMultinodeLocation()));

  // Now confirm that a second message on the same name doesn't get remapped.
  const char *kExpectedBazMultinodeLocation =
      "{ \"name\": \"/batman\", \"type\": \".aos.baz\", \"max_size\": 5, "
      "\"source_node\": \"pi1\" }";
  EXPECT_EQ(
      FlatbufferToJson(GetChannel(config, "/batman", ".aos.baz", "app1", pi1)),
      kExpectedBazMultinodeLocation);
}

// Tests that we can lookup a location with a glob
TEST_F(ConfigurationTest, GetChannelGlob) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
  const Node *pi1 = GetNode(&config.message(), "pi1");

  // Confirm that a glob with nothing after it matches.
  EXPECT_THAT(GetChannel(config, "/magic/string", ".aos.bar", "app7", pi1),
              aos::testing::FlatbufferEq(ExpectedMultinodeLocation()));

  // Now confirm that glob with something following it matches and renames
  // correctly.
  const char *kExpectedSubfolderMultinodeLocation =
      "{ \"name\": \"/foo/testing\", \"type\": \".aos.bar\", \"max_size\": "
      "5, \"source_node\": \"pi1\" }";
  EXPECT_EQ(FlatbufferToJson(GetChannel(config, "/magic/string/testing",
                                        ".aos.bar", "app7", pi1)),
            kExpectedSubfolderMultinodeLocation);
}

// Tests that we reject a configuration which has a nodes list, but has channels
// withoout source_node filled out.
TEST_F(ConfigurationDeathTest, InvalidSourceNode) {
  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config =
            ReadConfig(ArtifactPath("aos/testdata/invalid_nodes.json"));
      },
      "source_node");

  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config =
            ReadConfig(ArtifactPath("aos/testdata/invalid_source_node.json"));
      },
      "source_node");

  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config = ReadConfig(
            ArtifactPath("aos/testdata/invalid_destination_node.json"));
      },
      "destination_nodes");

  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config =
            ReadConfig(ArtifactPath("aos/testdata/self_forward.json"));
      },
      "forwarding data to itself");
}

// Tests that our node writable helpers work as intended.
TEST_F(ConfigurationTest, ChannelIsSendableOnNode) {
  FlatbufferDetachedBuffer<Channel> good_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "foo"
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> bad_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar"
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Node> node(JsonToFlatbuffer(
      R"node({
  "name": "foo"
})node",
      Node::MiniReflectTypeTable()));

  EXPECT_TRUE(
      ChannelIsSendableOnNode(&good_channel.message(), &node.message()));
  EXPECT_FALSE(
      ChannelIsSendableOnNode(&bad_channel.message(), &node.message()));
}

// Tests that our node readable and writable helpers work as intended.
TEST_F(ConfigurationTest, ChannelIsReadableOnNode) {
  FlatbufferDetachedBuffer<Channel> good_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "destination_nodes": [
    {
      "name": "baz"
    },
    {
      "name": "foo"
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> bad_channel1(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar"
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> bad_channel2(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "destination_nodes": [
    {
      "name": "baz"
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Node> node(JsonToFlatbuffer(
      R"node({
  "name": "foo"
})node",
      Node::MiniReflectTypeTable()));

  EXPECT_TRUE(
      ChannelIsReadableOnNode(&good_channel.message(), &node.message()));
  EXPECT_FALSE(
      ChannelIsReadableOnNode(&bad_channel1.message(), &node.message()));
  EXPECT_FALSE(
      ChannelIsReadableOnNode(&bad_channel2.message(), &node.message()));
}

// Tests that our channel is forwarded helpers work as intended.
TEST_F(ConfigurationTest, ChannelIsForwardedFromNode) {
  FlatbufferDetachedBuffer<Channel> forwarded_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "destination_nodes": [
    {
      "name": "baz"
    },
    {
      "name": "foo"
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> single_node_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping"
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> zero_length_vector_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "destination_nodes": [
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Node> node(JsonToFlatbuffer(
      R"node({
  "name": "bar"
})node",
      Node::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Node> readable_node(JsonToFlatbuffer(
      R"node({
  "name": "foo"
})node",
      Node::MiniReflectTypeTable()));

  EXPECT_TRUE(ChannelIsForwardedFromNode(&forwarded_channel.message(),
                                         &node.message()));
  EXPECT_FALSE(ChannelIsForwardedFromNode(&forwarded_channel.message(),
                                          &readable_node.message()));
  EXPECT_FALSE(
      ChannelIsForwardedFromNode(&single_node_channel.message(), nullptr));
  EXPECT_FALSE(ChannelIsForwardedFromNode(&zero_length_vector_channel.message(),
                                          &node.message()));
}

// Tests that our node message is logged helpers work as intended.
TEST_F(ConfigurationTest, ChannelMessageIsLoggedOnNode) {
  FlatbufferDetachedBuffer<Channel> logged_on_self_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "destination_nodes": [
    {
      "name": "baz"
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> not_logged_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "logger": "NOT_LOGGED",
  "destination_nodes": [
    {
      "name": "baz",
      "timestamp_logger": "LOCAL_LOGGER"
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> logged_on_remote_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "logger": "REMOTE_LOGGER",
  "logger_nodes": ["baz"],
  "destination_nodes": [
    {
      "name": "baz"
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> logged_on_separate_logger_node_channel(
      JsonToFlatbuffer(
          R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "logger": "REMOTE_LOGGER",
  "logger_nodes": ["foo"],
  "destination_nodes": [
    {
      "name": "baz"
    }
  ]
})channel",
          Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> logged_on_both_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "logger": "LOCAL_AND_REMOTE_LOGGER",
  "logger_nodes": ["baz"],
  "destination_nodes": [
    {
      "name": "baz"
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Node> foo_node(JsonToFlatbuffer(
      R"node({
  "name": "foo"
})node",
      Node::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Node> bar_node(JsonToFlatbuffer(
      R"node({
  "name": "bar"
})node",
      Node::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Node> baz_node(JsonToFlatbuffer(
      R"node({
  "name": "baz"
})node",
      Node::MiniReflectTypeTable()));

  // Local logger.
  EXPECT_FALSE(ChannelMessageIsLoggedOnNode(&logged_on_self_channel.message(),
                                            &foo_node.message()));
  EXPECT_TRUE(ChannelMessageIsLoggedOnNode(&logged_on_self_channel.message(),
                                           &bar_node.message()));
  EXPECT_FALSE(ChannelMessageIsLoggedOnNode(&logged_on_self_channel.message(),
                                            &baz_node.message()));
  EXPECT_TRUE(
      ChannelMessageIsLoggedOnNode(&logged_on_self_channel.message(), nullptr));

  // No logger.
  EXPECT_FALSE(ChannelMessageIsLoggedOnNode(&not_logged_channel.message(),
                                            &foo_node.message()));
  EXPECT_FALSE(ChannelMessageIsLoggedOnNode(&not_logged_channel.message(),
                                            &bar_node.message()));
  EXPECT_FALSE(ChannelMessageIsLoggedOnNode(&not_logged_channel.message(),
                                            &baz_node.message()));
  EXPECT_FALSE(
      ChannelMessageIsLoggedOnNode(&not_logged_channel.message(), nullptr));

  // Remote logger.
  EXPECT_FALSE(ChannelMessageIsLoggedOnNode(&logged_on_remote_channel.message(),
                                            &foo_node.message()));
  EXPECT_FALSE(ChannelMessageIsLoggedOnNode(&logged_on_remote_channel.message(),
                                            &bar_node.message()));
  EXPECT_TRUE(ChannelMessageIsLoggedOnNode(&logged_on_remote_channel.message(),
                                           &baz_node.message()));

  // Separate logger.
  EXPECT_TRUE(ChannelMessageIsLoggedOnNode(
      &logged_on_separate_logger_node_channel.message(), &foo_node.message()));
  EXPECT_FALSE(ChannelMessageIsLoggedOnNode(
      &logged_on_separate_logger_node_channel.message(), &bar_node.message()));
  EXPECT_FALSE(ChannelMessageIsLoggedOnNode(
      &logged_on_separate_logger_node_channel.message(), &baz_node.message()));

  // Logged in multiple places.
  EXPECT_FALSE(ChannelMessageIsLoggedOnNode(&logged_on_both_channel.message(),
                                            &foo_node.message()));
  EXPECT_TRUE(ChannelMessageIsLoggedOnNode(&logged_on_both_channel.message(),
                                           &bar_node.message()));
  EXPECT_TRUE(ChannelMessageIsLoggedOnNode(&logged_on_both_channel.message(),
                                           &baz_node.message()));
}

// Tests that our node message is logged helpers work as intended.
TEST_F(ConfigurationDeathTest, ChannelMessageIsLoggedOnNode) {
  FlatbufferDetachedBuffer<Channel> logged_on_both_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "logger": "LOCAL_AND_REMOTE_LOGGER",
  "logger_nodes": ["baz"],
  "destination_nodes": [
    {
      "name": "baz"
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> logged_on_separate_logger_node_channel(
      JsonToFlatbuffer(
          R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "logger": "REMOTE_LOGGER",
  "logger_nodes": ["foo"],
  "destination_nodes": [
    {
      "name": "baz"
    }
  ]
})channel",
          Channel::MiniReflectTypeTable()));

  EXPECT_DEATH(
      {
        ChannelMessageIsLoggedOnNode(&logged_on_both_channel.message(),
                                     nullptr);
      },
      "Unsupported logging configuration in a single node world");
  EXPECT_DEATH(
      {
        ChannelMessageIsLoggedOnNode(
            &logged_on_separate_logger_node_channel.message(), nullptr);
      },
      "Unsupported logging configuration in a single node world");
}

// Tests that our forwarding timestamps are logged helpers work as intended.
TEST_F(ConfigurationTest, ConnectionDeliveryTimeIsLoggedOnNode) {
  FlatbufferDetachedBuffer<Channel> logged_on_self_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "logger": "REMOTE_LOGGER",
  "logger_nodes": ["baz"],
  "destination_nodes": [
    {
      "name": "baz"
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> not_logged_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "logger": "NOT_LOGGED",
  "destination_nodes": [
    {
      "name": "baz",
      "timestamp_logger": "NOT_LOGGED"
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> logged_on_remote_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "destination_nodes": [
    {
      "name": "baz",
      "timestamp_logger": "REMOTE_LOGGER",
      "timestamp_logger_nodes": ["bar"]
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> logged_on_separate_logger_node_channel(
      JsonToFlatbuffer(
          R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "logger": "REMOTE_LOGGER",
  "logger_nodes": ["foo"],
  "destination_nodes": [
    {
      "name": "baz",
      "timestamp_logger": "REMOTE_LOGGER",
      "timestamp_logger_nodes": ["foo"]
    }
  ]
})channel",
          Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Channel> logged_on_both_channel(JsonToFlatbuffer(
      R"channel({
  "name": "/test",
  "type": "aos.examples.Ping",
  "source_node": "bar",
  "destination_nodes": [
    {
      "name": "baz",
      "timestamp_logger": "LOCAL_AND_REMOTE_LOGGER",
      "timestamp_logger_nodes": ["bar"]
    }
  ]
})channel",
      Channel::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Node> foo_node(JsonToFlatbuffer(
      R"node({
  "name": "foo"
})node",
      Node::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Node> bar_node(JsonToFlatbuffer(
      R"node({
  "name": "bar"
})node",
      Node::MiniReflectTypeTable()));

  FlatbufferDetachedBuffer<Node> baz_node(JsonToFlatbuffer(
      R"node({
  "name": "baz"
})node",
      Node::MiniReflectTypeTable()));

  // Local logger.
  EXPECT_FALSE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_self_channel.message(), &baz_node.message(),
      &foo_node.message()));
  EXPECT_FALSE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_self_channel.message(), &baz_node.message(),
      &bar_node.message()));
  EXPECT_TRUE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_self_channel.message(), &baz_node.message(),
      &baz_node.message()));

  // No logger means.
  EXPECT_FALSE(ConnectionDeliveryTimeIsLoggedOnNode(
      &not_logged_channel.message(), &baz_node.message(), &foo_node.message()));
  EXPECT_FALSE(ConnectionDeliveryTimeIsLoggedOnNode(
      &not_logged_channel.message(), &baz_node.message(), &bar_node.message()));
  EXPECT_FALSE(ConnectionDeliveryTimeIsLoggedOnNode(
      &not_logged_channel.message(), &baz_node.message(), &baz_node.message()));

  // Remote logger.
  EXPECT_FALSE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_remote_channel.message(), &baz_node.message(),
      &foo_node.message()));
  EXPECT_TRUE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_remote_channel.message(), &baz_node.message(),
      &bar_node.message()));
  EXPECT_FALSE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_remote_channel.message(), &baz_node.message(),
      &baz_node.message()));

  // Separate logger.
  EXPECT_TRUE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_separate_logger_node_channel.message(), &baz_node.message(),
      &foo_node.message()));
  EXPECT_FALSE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_separate_logger_node_channel.message(), &baz_node.message(),
      &bar_node.message()));
  EXPECT_FALSE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_separate_logger_node_channel.message(), &baz_node.message(),
      &baz_node.message()));

  // Logged on both the node and a remote node.
  EXPECT_FALSE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_both_channel.message(), &baz_node.message(),
      &foo_node.message()));
  EXPECT_TRUE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_both_channel.message(), &baz_node.message(),
      &bar_node.message()));
  EXPECT_TRUE(ConnectionDeliveryTimeIsLoggedOnNode(
      &logged_on_both_channel.message(), &baz_node.message(),
      &baz_node.message()));
}

// Tests that we can deduce source nodes from a multinode config.
TEST_F(ConfigurationTest, SourceNodeNames) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1_multinode.json"));

  // This is a bit simplistic in that it doesn't test deduplication, but it does
  // exercise a lot of the logic.
  EXPECT_THAT(
      SourceNodeNames(&config.message(), config.message().nodes()->Get(0)),
      ::testing::ElementsAreArray({"pi2"}));
  EXPECT_THAT(
      SourceNodeNames(&config.message(), config.message().nodes()->Get(1)),
      ::testing::ElementsAreArray({"pi1"}));
}

// Tests that we can deduce destination nodes from a multinode config.
TEST_F(ConfigurationTest, DestinationNodeNames) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1_multinode.json"));

  // This is a bit simplistic in that it doesn't test deduplication, but it does
  // exercise a lot of the logic.
  EXPECT_THAT(
      DestinationNodeNames(&config.message(), config.message().nodes()->Get(0)),
      ::testing::ElementsAreArray({"pi2"}));
  EXPECT_THAT(
      DestinationNodeNames(&config.message(), config.message().nodes()->Get(1)),
      ::testing::ElementsAreArray({"pi1"}));
}

// Tests that we can pull out all the nodes.
TEST_F(ConfigurationTest, GetNodes) {
  {
    FlatbufferDetachedBuffer<Configuration> config =
        ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
    const Node *pi1 = GetNode(&config.message(), "pi1");
    const Node *pi2 = GetNode(&config.message(), "pi2");

    EXPECT_THAT(GetNodes(&config.message()), ::testing::ElementsAre(pi1, pi2));
  }

  {
    FlatbufferDetachedBuffer<Configuration> config =
        ReadConfig(ArtifactPath("aos/testdata/config1.json"));
    EXPECT_THAT(GetNodes(&config.message()), ::testing::ElementsAre(nullptr));
  }
}

// Tests that we can pull out all the nodes with a tag.
TEST_F(ConfigurationTest, GetNodesWithTag) {
  {
    FlatbufferDetachedBuffer<Configuration> config =
        ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
    const Node *pi1 = GetNode(&config.message(), "pi1");
    const Node *pi2 = GetNode(&config.message(), "pi2");

    EXPECT_THAT(GetNodesWithTag(&config.message(), "a"),
                ::testing::ElementsAre(pi1));
    EXPECT_THAT(GetNodesWithTag(&config.message(), "b"),
                ::testing::ElementsAre(pi2));
    EXPECT_THAT(GetNodesWithTag(&config.message(), "c"),
                ::testing::ElementsAre(pi1, pi2));
  }

  {
    FlatbufferDetachedBuffer<Configuration> config =
        ReadConfig(ArtifactPath("aos/testdata/config1.json"));
    EXPECT_THAT(GetNodesWithTag(&config.message(), "arglfish"),
                ::testing::ElementsAre(nullptr));
  }
}

// Tests that we can check if a node has a tag.
TEST_F(ConfigurationTest, NodeHasTag) {
  {
    FlatbufferDetachedBuffer<Configuration> config =
        ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
    const Node *pi1 = GetNode(&config.message(), "pi1");
    const Node *pi2 = GetNode(&config.message(), "pi2");

    EXPECT_TRUE(NodeHasTag(pi1, "a"));
    EXPECT_FALSE(NodeHasTag(pi2, "a"));
    EXPECT_FALSE(NodeHasTag(pi1, "b"));
    EXPECT_TRUE(NodeHasTag(pi2, "b"));
    EXPECT_TRUE(NodeHasTag(pi1, "c"));
    EXPECT_TRUE(NodeHasTag(pi2, "c"));
    EXPECT_FALSE(NodeHasTag(pi1, "nope"));
    EXPECT_FALSE(NodeHasTag(pi2, "nope"));
  }

  EXPECT_TRUE(NodeHasTag(nullptr, "arglfish"));
}

// Tests that we can extract a node index from a config.
TEST_F(ConfigurationTest, GetNodeIndex) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
  FlatbufferDetachedBuffer<Configuration> config2 =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
  const Node *pi1 = GetNode(&config.message(), "pi1");
  const Node *pi2 = GetNode(&config.message(), "pi2");

  // Try the normal case.
  EXPECT_EQ(GetNodeIndex(&config.message(), pi1), 0);
  EXPECT_EQ(GetNodeIndex(&config.message(), pi2), 1);

  // Now try if we have node pointers from a different message.
  EXPECT_EQ(GetNodeIndex(&config2.message(), pi1), 0);
  EXPECT_EQ(GetNodeIndex(&config2.message(), pi2), 1);

  // And now try string names.
  EXPECT_EQ(GetNodeIndex(&config2.message(), pi1->name()->string_view()), 0);
  EXPECT_EQ(GetNodeIndex(&config2.message(), pi2->name()->string_view()), 1);
}

// Tests that GetNodeOrDie handles both single and multi-node worlds and returns
// valid nodes.
TEST_F(ConfigurationDeathTest, GetNodeOrDie) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
  FlatbufferDetachedBuffer<Configuration> config2 =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
  {
    // Simple case, nullptr -> nullptr
    FlatbufferDetachedBuffer<Configuration> single_node_config =
        ReadConfig(ArtifactPath("aos/testdata/config1.json"));
    EXPECT_EQ(nullptr, GetNodeOrDie(&single_node_config.message(), nullptr));
    EXPECT_EQ(nullptr, GetNodeOrDie(&single_node_config.message(), ""));

    // Confirm that we die when a node is passed in.
    EXPECT_DEATH(
        {
          GetNodeOrDie(&single_node_config.message(),
                       config.message().nodes()->Get(0));
        },
        "Provided a node name of 'pi1' in a single node world.");
    EXPECT_DEATH(
        {
          GetNodeOrDie(&single_node_config.message(),
                       config.message().nodes()->Get(0)->name()->string_view());
        },
        "Provided a node name of 'pi1' in a single node world.");
  }

  const Node *pi1 = GetNode(&config.message(), "pi1");
  // Now try a lookup using a node from a different instance of the config.
  EXPECT_EQ(pi1,
            GetNodeOrDie(&config.message(), config2.message().nodes()->Get(0)));
  EXPECT_EQ(pi1, GetNodeOrDie(
                     &config.message(),
                     config2.message().nodes()->Get(0)->name()->string_view()));
}

TEST_F(ConfigurationTest, GetNodeFromHostname) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
  {
    const Node *pi1 = GetNodeFromHostname(&config.message(), "raspberrypi");
    ASSERT_TRUE(pi1 != nullptr);
    EXPECT_EQ("pi1", pi1->name()->string_view());
  }
  {
    const Node *pi2 = GetNodeFromHostname(&config.message(), "raspberrypi2");
    ASSERT_TRUE(pi2 != nullptr);
    EXPECT_EQ("pi2", pi2->name()->string_view());
  }
  EXPECT_EQ(nullptr, GetNodeFromHostname(&config.message(), "raspberrypi3"));
  EXPECT_EQ(nullptr, GetNodeFromHostname(&config.message(), "localhost"));
  EXPECT_EQ(nullptr, GetNodeFromHostname(&config.message(), "3"));
}

TEST_F(ConfigurationTest, GetNodeFromHostnames) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode_hostnames.json"));
  {
    const Node *pi1 = GetNodeFromHostname(&config.message(), "raspberrypi");
    ASSERT_TRUE(pi1 != nullptr);
    EXPECT_EQ("pi1", pi1->name()->string_view());
  }
  {
    const Node *pi2 = GetNodeFromHostname(&config.message(), "raspberrypi2");
    ASSERT_TRUE(pi2 != nullptr);
    EXPECT_EQ("pi2", pi2->name()->string_view());
  }
  {
    const Node *pi2 = GetNodeFromHostname(&config.message(), "raspberrypi3");
    ASSERT_TRUE(pi2 != nullptr);
    EXPECT_EQ("pi2", pi2->name()->string_view());
  }
  {
    const Node *pi2 = GetNodeFromHostname(&config.message(), "other");
    ASSERT_TRUE(pi2 != nullptr);
    EXPECT_EQ("pi2", pi2->name()->string_view());
  }
  EXPECT_EQ(nullptr, GetNodeFromHostname(&config.message(), "raspberrypi4"));
  EXPECT_EQ(nullptr, GetNodeFromHostname(&config.message(), "localhost"));
  EXPECT_EQ(nullptr, GetNodeFromHostname(&config.message(), "3"));
}

TEST_F(ConfigurationTest, GetNodeFromRegexHostname) {
  FlatbufferDetachedBuffer<Configuration> config = ReadConfig(
      ArtifactPath("aos/testdata/good_multinode_regex_hostname.json"));
  {
    const Node *pi1 = GetNodeFromHostname(&config.message(), "device-123-1");
    ASSERT_TRUE(pi1 != nullptr);
    EXPECT_EQ("pi1", pi1->name()->string_view());
  }
  {
    const Node *pi2 = GetNodeFromHostname(&config.message(), "device-456-2");
    ASSERT_TRUE(pi2 != nullptr);
    EXPECT_EQ("pi2", pi2->name()->string_view());
  }
  {
    const Node *pi2 = GetNodeFromHostname(&config.message(), "device-789-2");
    ASSERT_TRUE(pi2 != nullptr);
    EXPECT_EQ("pi2", pi2->name()->string_view());
  }
  {
    const Node *pi2 = GetNodeFromHostname(&config.message(), "device--2");
    ASSERT_TRUE(pi2 != nullptr);
    EXPECT_EQ("pi2", pi2->name()->string_view());
  }
  EXPECT_EQ(nullptr, GetNodeFromHostname(&config.message(), "device"));
  EXPECT_EQ(nullptr, GetNodeFromHostname(&config.message(), "device-abc-1"));
  EXPECT_EQ(nullptr, GetNodeFromHostname(&config.message(), "3"));
}

// Tests that SourceNodeIndex reasonably handles a multi-node log file.
TEST_F(ConfigurationTest, SourceNodeIndex) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
  std::vector<size_t> result = SourceNodeIndex(&config.message());

  EXPECT_THAT(result, ::testing::ElementsAreArray({0, 0, 0, 1, 0, 0}));
}

// Tests that SourceNode reasonably handles both single and multi-node configs.
TEST_F(ConfigurationTest, SourceNode) {
  {
    FlatbufferDetachedBuffer<Configuration> config_single_node =
        ReadConfig(ArtifactPath("aos/testdata/config1.json"));
    const Node *result =
        SourceNode(&config_single_node.message(),
                   config_single_node.message().channels()->Get(0));
    EXPECT_EQ(result, nullptr);
  }

  {
    FlatbufferDetachedBuffer<Configuration> config_multi_node =
        ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));
    size_t pi1_channels = 0;
    size_t pi2_channels = 0;
    for (const aos::Channel *channel :
         *config_multi_node.message().channels()) {
      const Node *result = SourceNode(&config_multi_node.message(), channel);
      if (channel->source_node()->string_view() == "pi1") {
        ++pi1_channels;
        EXPECT_EQ(result, config_multi_node.message().nodes()->Get(0));
      } else {
        ++pi2_channels;
        EXPECT_EQ(result, config_multi_node.message().nodes()->Get(1));
      }
    }
    EXPECT_GT(pi1_channels, 0u);
    EXPECT_GT(pi2_channels, 0u);
  }
}

// Tests that we reject invalid logging configurations.
TEST_F(ConfigurationDeathTest, InvalidLoggerConfig) {
  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config = ReadConfig(
            ArtifactPath("aos/testdata/invalid_logging_configuration.json"));
      },
      "Logging timestamps without data");
}

// Tests that we reject duplicate timestamp destination node configurations.
TEST_F(ConfigurationDeathTest, DuplicateTimestampDestinationNodes) {
  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config = ReadConfig(
            ArtifactPath("aos/testdata/duplicate_destination_nodes.json"));
      },
      "Found duplicate timestamp_logger_nodes in");
}

// Tests that we reject duplicate logger node configurations for a channel's
// data.
TEST_F(ConfigurationDeathTest, DuplicateLoggerNodes) {
  EXPECT_DEATH(
      {
        FlatbufferDetachedBuffer<Configuration> config = ReadConfig(
            ArtifactPath("aos/testdata/duplicate_logger_nodes.json"));
      },
      "Found duplicate logger_nodes in");
}

// Tests that we properly compute the queue size for the provided duration.
TEST_F(ConfigurationTest, QueueSize) {
  EXPECT_EQ(QueueSize(100, chrono::seconds(2)), 200);
  EXPECT_EQ(QueueSize(200, chrono::seconds(2)), 400);
  EXPECT_EQ(QueueSize(100, chrono::seconds(6)), 600);
  EXPECT_EQ(QueueSize(100, chrono::milliseconds(10)), 1);
  EXPECT_EQ(QueueSize(100, chrono::milliseconds(10) - chrono::nanoseconds(1)),
            1);
  EXPECT_EQ(QueueSize(100, chrono::milliseconds(10) - chrono::nanoseconds(2)),
            1);
}

// Tests that we compute scratch buffer size correctly too.
TEST_F(ConfigurationTest, QueueScratchBufferSize) {
  const aos::FlatbufferDetachedBuffer<Channel> channel =
      JsonToFlatbuffer<Channel>(
          "{ \"name\": \"/foo\", \"type\": \".aos.bar\", \"num_readers\": 5, "
          "\"num_senders\": 10 }");
  EXPECT_EQ(QueueScratchBufferSize(&channel.message()), 15);
}

// Tests that GetSchema returns schema of specified type
TEST_F(ConfigurationTest, GetSchema) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testing/ping_pong/pingpong_config.json"));
  FlatbufferVector<reflection::Schema> expected_schema =
      FileToFlatbuffer<reflection::Schema>(
          ArtifactPath("aos/testing/ping_pong/ping.bfbs"));
  EXPECT_EQ(FlatbufferToJson(GetSchema(&config.message(), "aos.examples.Ping")),
            FlatbufferToJson(expected_schema));
  EXPECT_EQ(GetSchema(&config.message(), "invalid_name"), nullptr);
}

// Tests that GetSchema template returns schema of specified type
TEST_F(ConfigurationTest, GetSchemaTemplate) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testing/ping_pong/pingpong_config.json"));
  FlatbufferVector<reflection::Schema> expected_schema =
      FileToFlatbuffer<reflection::Schema>(
          ArtifactPath("aos/testing/ping_pong/ping.bfbs"));
  EXPECT_EQ(FlatbufferToJson(GetSchema<aos::examples::Ping>(&config.message())),
            FlatbufferToJson(expected_schema));
}

// Tests that GetSchemaDetachedBuffer returns detached buffer of specified type
TEST_F(ConfigurationTest, GetSchemaDetachedBuffer) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testing/ping_pong/pingpong_config.json"));
  FlatbufferVector<reflection::Schema> expected_schema =
      FileToFlatbuffer<reflection::Schema>(
          ArtifactPath("aos/testing/ping_pong/ping.bfbs"));
  EXPECT_EQ(FlatbufferToJson(
                GetSchemaDetachedBuffer(&config.message(), "aos.examples.Ping")
                    .value()),
            FlatbufferToJson(expected_schema));
  EXPECT_EQ(GetSchemaDetachedBuffer(&config.message(), "invalid_name"),
            std::nullopt);
}

// Tests that we can use a utility to add individual channels to a single-node
// config.
TEST_F(ConfigurationTest, AddChannelToConfigSingleNode) {
  FlatbufferDetachedBuffer<Configuration> base_config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));

  FlatbufferVector<reflection::Schema> schema =
      FileToFlatbuffer<reflection::Schema>(
          ArtifactPath("aos/testing/ping_pong/ping.bfbs"));

  FlatbufferDetachedBuffer<Configuration> new_config =
      AddChannelToConfiguration(&base_config.message(), "/new", schema);

  ASSERT_EQ(new_config.message().channels()->size(),
            base_config.message().channels()->size() + 1);

  const Channel *channel =
      GetChannel(new_config, "/new", "aos.examples.Ping", "", nullptr);
  ASSERT_TRUE(channel != nullptr);
  ASSERT_TRUE(channel->has_schema());
  // Check that we don't populate channel settings that we don't override the
  // defaults of.
  ASSERT_FALSE(channel->has_frequency());
}

// Tests that we can use a utility to add individual channels to a multi-node
// config.
TEST_F(ConfigurationTest, AddChannelToConfigMultiNode) {
  FlatbufferDetachedBuffer<Configuration> base_config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));

  FlatbufferVector<reflection::Schema> schema =
      FileToFlatbuffer<reflection::Schema>(
          ArtifactPath("aos/testing/ping_pong/ping.bfbs"));

  aos::ChannelT channel_overrides;
  channel_overrides.frequency = 649;
  FlatbufferDetachedBuffer<Configuration> new_config =
      AddChannelToConfiguration(&base_config.message(), "/new", schema,
                                GetNode(&base_config.message(), "pi1"),
                                channel_overrides);

  ASSERT_EQ(new_config.message().channels()->size(),
            base_config.message().channels()->size() + 1);

  const Channel *channel =
      GetChannel(new_config, "/new", "aos.examples.Ping", "", nullptr);
  ASSERT_TRUE(channel != nullptr);
  ASSERT_TRUE(channel->has_schema());
  ASSERT_TRUE(channel->has_source_node());
  ASSERT_EQ("pi1", channel->source_node()->string_view());
  ASSERT_EQ(649, channel->frequency());
}

class GetApplicationsContainingSubstringTest : public ConfigurationTest {};

// Tests that GetApplicationsContainingSubstring handles no applications in the
// config, and returns an empty list.
TEST_F(GetApplicationsContainingSubstringTest, NoApps) {
  {
    const FlatbufferDetachedBuffer<Configuration> config =
        JsonToFlatbuffer<Configuration>(R"config({
  "nodes": [
    {
      "name": "node1"
    },
    {
      "name": "node2"
    }
  ]
})config");
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "node1", "app");
    EXPECT_TRUE(result.empty());
  }
  {
    const FlatbufferDetachedBuffer<Configuration> config =
        JsonToFlatbuffer<Configuration>(R"config({
  "applications": [],
  "nodes": [
    {
      "name": "node1"
    },
    {
      "name": "node2"
    }
  ]
})config");
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "node1", "app");
    EXPECT_TRUE(result.empty());
  }
}

// Tests that GetApplicationsContainingSubstring returns the correct
// applications for a query on a single node config.
TEST_F(GetApplicationsContainingSubstringTest, SingleNode) {
  const FlatbufferDetachedBuffer<Configuration> config =
      JsonToFlatbuffer<Configuration>(R"config({
  "applications": [
    {
      "name": "foo"
    },
    {
      "name": "bar"
    },
    {
      "name": "baz",
      "autostart": false
    },
    {
      "name": "sparse"
    }
  ]
})config");
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "", "fo");
    EXPECT_EQ(result.size(), 1u);
    EXPECT_EQ(result[0]->name()->string_view(), "foo");
  }
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "", "ba",
                                           Autostart::kYes);
    EXPECT_EQ(result.size(), 1u);
    EXPECT_EQ(result[0]->name()->string_view(), "bar");
  }
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "", "ar");
    EXPECT_EQ(result.size(), 2u);
    EXPECT_EQ(result[0]->name()->string_view(), "bar");
    EXPECT_EQ(result[1]->name()->string_view(), "sparse");
  }
}

// Tests that GetApplicationsContainingSubstring returns the correct
// applications for a query on a multi node config.
TEST_F(GetApplicationsContainingSubstringTest, MultiNode) {
  const FlatbufferDetachedBuffer<Configuration> config =
      JsonToFlatbuffer<Configuration>(R"config({
  "applications": [
    {
      "name": "foo1",
      "nodes": [
        "node1",
        "node2"
      ]
    },
    {
      "name": "foo2",
      "nodes": [
        "node2",
        "node3"
      ]
    },
    {
      "name": "bar",
      "nodes": [
        "node1",
        "node2"
      ]
    },
    {
      "name": "baz",
      "nodes": [
        "node2"
      ],
      "autostart": false
    },
    {
      "name": "sparse",
      "nodes": [
        "node2",
        "node3"
      ]
    }
  ],
  "nodes": [
    {
      "name": "node1"
    },
    {
      "name": "node2"
    },
    {
      "name": "node3"
    }
  ]
})config");
  // If node_name is empty, we should get back all apps that contain the
  // substring.
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "", "foo");
    EXPECT_EQ(result.size(), 2u);
    EXPECT_EQ(result[0]->name()->string_view(), "foo1");
    EXPECT_EQ(result[1]->name()->string_view(), "foo2");
  }
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "", "ba");
    EXPECT_EQ(result.size(), 2u);
    EXPECT_EQ(result[0]->name()->string_view(), "bar");
    EXPECT_EQ(result[1]->name()->string_view(), "baz");
  }
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "", "ar");
    EXPECT_EQ(result.size(), 2u);
    EXPECT_EQ(result[0]->name()->string_view(), "bar");
    EXPECT_EQ(result[1]->name()->string_view(), "sparse");
  }
  // If node_name has a value, we should get apps filtered by substring and
  // node.
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "node1", "foo");
    EXPECT_EQ(result.size(), 1u);
    EXPECT_EQ(result[0]->name()->string_view(), "foo1");
  }
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "node2", "foo");
    EXPECT_EQ(result.size(), 2u);
    EXPECT_EQ(result[0]->name()->string_view(), "foo1");
    EXPECT_EQ(result[1]->name()->string_view(), "foo2");
  }
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "node1", "ba");
    EXPECT_EQ(result.size(), 1u);
    EXPECT_EQ(result[0]->name()->string_view(), "bar");
  }
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "node2", "ba");
    EXPECT_EQ(result.size(), 2u);
    EXPECT_EQ(result[0]->name()->string_view(), "bar");
    EXPECT_EQ(result[1]->name()->string_view(), "baz");
  }
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "node3", "ar");
    EXPECT_EQ(result.size(), 1u);
    EXPECT_EQ(result[0]->name()->string_view(), "sparse");
  }
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "node2", "ar");
    EXPECT_EQ(result.size(), 2u);
    EXPECT_EQ(result[0]->name()->string_view(), "bar");
    EXPECT_EQ(result[1]->name()->string_view(), "sparse");
  }
  // If autostart is kYes, we should get apps filtered by substring and
  // autostart (and node, if specified).
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "", "ba",
                                           Autostart::kYes);
    EXPECT_EQ(result.size(), 1u);
    EXPECT_EQ(result[0]->name()->string_view(), "bar");
  }
  {
    const std::vector<const Application *> result =
        GetApplicationsContainingSubstring(&config.message(), "node2", "ba",
                                           Autostart::kYes);
    EXPECT_EQ(result.size(), 1u);
    EXPECT_EQ(result[0]->name()->string_view(), "bar");
  }
}

class GetApplicationsContainingSubstringDeathTest
    : public GetApplicationsContainingSubstringTest {};

// Tests that GetApplicationsContainingSubstring fails if the provided substring
// is empty.
TEST_F(GetApplicationsContainingSubstringDeathTest, EmptySubstring) {
  const FlatbufferDetachedBuffer<Configuration> config =
      JsonToFlatbuffer<Configuration>(R"config({
  "applications": [
    {
      "name": "foo1",
      "nodes": [
        "node1",
        "node2"
      ]
    },
    {
      "name": "foo2",
      "nodes": [
        "node2",
        "node3"
      ]
    },
    {
      "name": "bar",
      "nodes": [
        "node1",
        "node2"
      ]
    },
    {
      "name": "sparse",
      "nodes": [
        "node2",
        "node3"
      ]
    }
  ],
  "nodes": [
    {
      "name": "node1"
    },
    {
      "name": "node2"
    },
    {
      "name": "node3"
    }
  ]
})config");
  EXPECT_DEATH(
      GetApplicationsContainingSubstring(&config.message(), "node2", ""),
      "substring cannot be empty");
}

// Create a new configuration with the specified channel removed.
// Initially there must be exactly one channel in the base_config that matches
// the criteria. Check to make sure the new configuration has one less channel,
// and that channel is the specified channel.
void TestGetPartialConfiguration(const Configuration &base_config,
                                 std::string_view test_channel_name,
                                 std::string_view test_channel_type) {
  const Channel *channel_from_base_config = GetChannel(
      &base_config, test_channel_name, test_channel_type, "", nullptr);
  ASSERT_TRUE(channel_from_base_config != nullptr);

  const FlatbufferDetachedBuffer<Configuration> new_config =
      configuration::GetPartialConfiguration(
          base_config,
          // should_include_channel function
          [test_channel_name, test_channel_type](const Channel &channel) {
            if (channel.name()->string_view() == test_channel_name &&
                channel.type()->string_view() == test_channel_type) {
              ABSL_VLOG(1) << "Omitting channel from save_log, channel: "
                           << channel.name()->string_view() << ", "
                           << channel.type()->string_view();
              return false;
            }
            return true;
          });

  EXPECT_EQ(new_config.message().channels()->size(),
            base_config.channels()->size() - 1);

  channel_from_base_config = GetChannel(&base_config, test_channel_name,
                                        test_channel_type, "", nullptr);
  EXPECT_TRUE(channel_from_base_config != nullptr);

  const Channel *channel_from_new_config =
      GetChannel(new_config, test_channel_name, test_channel_type, "", nullptr);
  EXPECT_TRUE(channel_from_new_config == nullptr);
}

// Tests that we can use a utility to remove individual channels from a
// single-node config.
TEST_F(ConfigurationTest, RemoveChannelsFromConfigSingleNode) {
  FlatbufferDetachedBuffer<Configuration> base_config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));

  constexpr std::string_view test_channel_name = "/foo2";
  constexpr std::string_view test_channel_type = ".aos.bar";

  TestGetPartialConfiguration(base_config.message(), test_channel_name,
                              test_channel_type);
}

// Tests that we can use a utility to remove individual channels from a
// multi-node config.
TEST_F(ConfigurationTest, RemoveChannelsFromConfigMultiNode) {
  FlatbufferDetachedBuffer<Configuration> base_config =
      ReadConfig(ArtifactPath("aos/testdata/good_multinode.json"));

  constexpr std::string_view test_channel_name = "/batman";
  constexpr std::string_view test_channel_type = ".aos.baz";

  TestGetPartialConfiguration(base_config.message(), test_channel_name,
                              test_channel_type);
}

// Tests that schema validation fails when we fail to provide schemas for every
// channel.
TEST_F(ConfigurationDeathTest, ValidateAllSchemasAvailable) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));
  EXPECT_DEATH(MergeConfiguration(config, {}),
               "Failed to find schema.*.aos.bar");
}

// Test fixture for testing IsNodeFromConfiguration.
// Initializes multiple configurations which share the same node names.
// Use IsNodeFromConfiguration to check if a node is in a configuration.
class IsNodeFromConfigurationFixtureTest : public ConfigurationTest {
 protected:
  // Use unique_ptr for deferred initialization
  std::unique_ptr<FlatbufferDetachedBuffer<Configuration>> config1;
  std::unique_ptr<FlatbufferDetachedBuffer<Configuration>> config2;
  const Node *node1_config1;
  const Node *node2_config1;
  const Node *node1_config2;
  const Node *node2_config2;

  IsNodeFromConfigurationFixtureTest() {
    // Initialize configurations here
    config1 = std::make_unique<FlatbufferDetachedBuffer<Configuration>>(
        JsonToFlatbuffer(R"config({
          "nodes": [
            {"name": "node1"},
            {"name": "node2"}
          ]
        })config",
                         Configuration::MiniReflectTypeTable()));

    config2 = std::make_unique<FlatbufferDetachedBuffer<Configuration>>(
        JsonToFlatbuffer(R"config({
          "nodes": [
            {"name": "node1"},
            {"name": "node2"}
          ]
        })config",
                         Configuration::MiniReflectTypeTable()));

    // Initialize nodes after configuration initialization
    node1_config1 = config1->message().nodes()->Get(0);
    node2_config1 = config1->message().nodes()->Get(1);
    node1_config2 = config2->message().nodes()->Get(0);
    node2_config2 = config2->message().nodes()->Get(1);
  }

  void SetUp() override {
    ConfigurationTest::SetUp();
    // Any additional setup can go here.
  }
};

// Test case when node exists in the configuration.
TEST_F(IsNodeFromConfigurationFixtureTest, NodeExistsInConfiguration) {
  EXPECT_TRUE(IsNodeFromConfiguration(&config1->message(), node1_config1));
  EXPECT_TRUE(IsNodeFromConfiguration(&config1->message(), node2_config1));
}

// Test case when node does not exist in the configuration.
TEST_F(IsNodeFromConfigurationFixtureTest, NodeDoesNotExistsInConfiguration) {
  EXPECT_FALSE(IsNodeFromConfiguration(&config1->message(), node1_config2));
  EXPECT_FALSE(IsNodeFromConfiguration(&config1->message(), node2_config2));
}

// Test case for nodes with same names but from different configurations.
TEST_F(IsNodeFromConfigurationFixtureTest, SameNameDifferentConfiguration) {
  EXPECT_FALSE(IsNodeFromConfiguration(&config1->message(), node1_config2));
  EXPECT_FALSE(IsNodeFromConfiguration(&config1->message(), node2_config2));
  EXPECT_FALSE(IsNodeFromConfiguration(&config2->message(), node1_config1));
  EXPECT_FALSE(IsNodeFromConfiguration(&config2->message(), node2_config1));
}

// Test case for null pointers.
TEST_F(IsNodeFromConfigurationFixtureTest, NullPointers) {
  EXPECT_FALSE(IsNodeFromConfiguration(nullptr, nullptr));
  EXPECT_FALSE(IsNodeFromConfiguration(&config1->message(), nullptr));
  EXPECT_FALSE(IsNodeFromConfiguration(nullptr, node1_config1));
}

// Tests that SourceNode reasonably handles both single and multi-node configs.
TEST(IsNodeFromConfigurationTest, SingleNode) {
  FlatbufferDetachedBuffer<Configuration> config_single_node =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));
  EXPECT_TRUE(IsNodeFromConfiguration(&config_single_node.message(), nullptr));
}

// Tests that we can use a utility to remove individual channels from a
// multi-node config.
TEST_F(ConfigurationTest, MultinodeMerge) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/multinode_merge.json"));

  EXPECT_EQ(
      absl::StripSuffix(util::ReadFileToStringOrDie(ArtifactPath(
                            "aos/testdata/multinode_merge_expected.json")),
                        "\n"),
      FlatbufferToJson(config, {.multi_line = true}));
}

// Tests that ApplicationShouldStart correctly filters by autostart value.
TEST_F(ConfigurationTest, ApplicationShouldStartAutostartFilter) {
  const FlatbufferDetachedBuffer<Configuration> config =
      JsonToFlatbuffer<Configuration>(R"config({
          "applications": [
            {
              "name": "autostart_app",
              "autostart": true,
              "nodes": ["node1"]
            },
            {
              "name": "default_autostart_app",
              "nodes": ["node1"]
            },
            {
              "name": "no_autostart_app", 
              "autostart": false,
              "nodes": ["node1"]
            }
          ],
          "nodes": [
            {
              "name": "node1"
            }
          ]
        })config");

  const Node *node1 = GetNode(&config.message(), "node1");
  const Application *autostart_app =
      GetApplication(&config.message(), node1, "autostart_app");
  const Application *no_autostart_app =
      GetApplication(&config.message(), node1, "no_autostart_app");
  const Application *default_autostart_app =
      GetApplication(&config.message(), node1, "default_autostart_app");

  ASSERT_TRUE(autostart_app != nullptr);
  ASSERT_TRUE(no_autostart_app != nullptr);
  ASSERT_TRUE(default_autostart_app != nullptr);

  // Test Autostart::kDontCare - should accept all applications regardless of
  // autostart value
  EXPECT_TRUE(ApplicationShouldStart(&config.message(), node1, autostart_app,
                                     Autostart::kDontCare));
  EXPECT_TRUE(ApplicationShouldStart(&config.message(), node1, no_autostart_app,
                                     Autostart::kDontCare));
  EXPECT_TRUE(ApplicationShouldStart(
      &config.message(), node1, default_autostart_app, Autostart::kDontCare));

  // Test Autostart::kYes - should only accept applications with autostart=true
  EXPECT_TRUE(ApplicationShouldStart(&config.message(), node1, autostart_app,
                                     Autostart::kYes));
  EXPECT_FALSE(ApplicationShouldStart(&config.message(), node1,
                                      no_autostart_app, Autostart::kYes));
  EXPECT_TRUE(ApplicationShouldStart(&config.message(), node1,
                                     default_autostart_app,
                                     Autostart::kYes));  // default is true
}

// Tests GetNodesForApplication in single-node and multi-node configurations,
// including error handling for missing, empty, or unknown nodes.
TEST_F(ConfigurationTest, GetNodesForApplication) {
  // Single-node configuration returns a single nullptr.
  {
    const FlatbufferDetachedBuffer<Configuration> config =
        JsonToFlatbuffer<Configuration>(R"config({
          "applications": [
            {
              "name": "single_node_app"
            }
          ]
        })config");
    const Application *const app = config.message().applications()->Get(0);
    const Result<std::vector<const Node *>> nodes =
        GetNodesForApplication(&config.message(), app);
    ASSERT_TRUE(nodes.has_value());
    EXPECT_THAT(*nodes, ::testing::ElementsAre(nullptr));
  }

  // Multi-node configuration resolves configured nodes and errors on invalid
  // node specifications.
  {
    const FlatbufferDetachedBuffer<Configuration> config =
        JsonToFlatbuffer<Configuration>(R"config({
          "applications": [
            {
              "name": "multi_node_app",
              "nodes": ["node1", "node2"]
            },
            {
              "name": "missing_nodes_app"
            },
            {
              "name": "empty_nodes_app",
              "nodes": []
            },
            {
              "name": "unknown_node_app",
              "nodes": ["node1", "nonexistent"]
            }
          ],
          "nodes": [
            {
              "name": "node1"
            },
            {
              "name": "node2"
            }
          ]
        })config");
    const Node *const node1 = GetNode(&config.message(), "node1");
    const Node *const node2 = GetNode(&config.message(), "node2");
    ASSERT_NE(node1, nullptr);
    ASSERT_NE(node2, nullptr);

    const Result<std::vector<const Node *>> valid_nodes =
        GetNodesForApplication(&config.message(),
                               config.message().applications()->Get(0));
    ASSERT_TRUE(valid_nodes.has_value());
    EXPECT_THAT(*valid_nodes, ::testing::ElementsAre(node1, node2));

    EXPECT_FALSE(GetNodesForApplication(&config.message(),
                                        config.message().applications()->Get(1))
                     .has_value());
    EXPECT_FALSE(GetNodesForApplication(&config.message(),
                                        config.message().applications()->Get(2))
                     .has_value());
    EXPECT_FALSE(GetNodesForApplication(&config.message(),
                                        config.message().applications()->Get(3))
                     .has_value());
  }
}

// Test that our ABSL_DCHECK will reject an unsorted applications list when
// running in debug mode.
#ifndef NDEBUG
TEST_F(ConfigurationDeathTest, GetApplicationUnsortedApplications) {
  const aos::FlatbufferDetachedBuffer<Configuration> config =
      JsonToFlatbuffer<Configuration>(R"config({
  "applications": [
    {
      "name": "zebra_app"
    },
    {
      "name": "apple_app"
    }
  ]
})config");

  // The behavior in release mode is undefined when the applications are
  // not sorted, but it's too slow for GetApplication to check at runtime.

  // In debug mode, this will trigger the ABSL_DCHECK in GetApplication
  // because the applications are not sorted.
  // In release mode (NDEBUG defined), ABSL_DCHECK is a no-op, so it won't die.

  EXPECT_DEATH(
      { GetApplication(&config.message(), nullptr, "apple_app"); },
      "config->applications\\(\\) is not sorted by name");
}
#endif

// Tests that ChannelHash produces stable, unique, non-zero hashes.
TEST_F(ConfigurationTest, ChannelHash) {
#if !defined(AOS_SANITIZE_MEMORY) && !defined(AOS_SANITIZE_ADDRESS)
  aos::ScopedRealtime realtime;
#endif
  UUID hash1 = ChannelHash("/foo", ".aos.bar");
  UUID hash2 = ChannelHash("/foo", ".aos.bar");
  EXPECT_EQ(hash1, hash2);

  // Different name should produce a different hash.
  UUID hash3 = ChannelHash("/bar", ".aos.bar");
  EXPECT_NE(hash1, hash3);

  // Different type should produce a different hash.
  UUID hash4 = ChannelHash("/foo", ".aos.baz");
  EXPECT_NE(hash1, hash4);

  // The backend shouldn't just concatenate them.
  UUID hash5 = ChannelHash("/foo.aos.baz", "");
  EXPECT_NE(hash4, hash5);

  // The UUID should not be zero.
  EXPECT_NE(hash1, UUID::Zero());
  EXPECT_NE(hash2, UUID::Zero());
  EXPECT_NE(hash3, UUID::Zero());
  EXPECT_NE(hash4, UUID::Zero());
  EXPECT_NE(hash5, UUID::Zero());
}

// Tests that ChannelHash produces unique hashes for all channels in a real
// configuration.
TEST_F(ConfigurationTest, ChannelHashesAreUnique) {
  FlatbufferDetachedBuffer<Configuration> config =
      ReadConfig(ArtifactPath("aos/testdata/config1.json"));
  std::set<UUID> hashes;
  for (const Channel *c : *config.message().channels()) {
    UUID hash = ChannelHash(c);
    EXPECT_TRUE(hashes.insert(hash).second);
  }
}

// Tests that ChannelHash matches precalculated golden numbers.  This ensures
// that the hashing algorithm remains constant across upgrades.
TEST_F(ConfigurationTest, ChannelHashGoldenValues) {
#if !defined(AOS_SANITIZE_MEMORY) && !defined(AOS_SANITIZE_ADDRESS)
  aos::ScopedRealtime realtime;
#endif
  char buf[UUID::kStringSize + 1];

  ChannelHash("/foo", ".aos.bar").CopyTo(buf);
  buf[UUID::kStringSize] = '\0';
  EXPECT_STREQ(buf, "fadf6e00-edd3-d48b-bb67-2beb6efadb1a");

  ChannelHash("/batman", ".aos.baz").CopyTo(buf);
  buf[UUID::kStringSize] = '\0';
  EXPECT_STREQ(buf, "ed2086a9-077b-a29f-f279-8748eb377156");

  ChannelHash("/aos/report", ".aos.timing.Report").CopyTo(buf);
  buf[UUID::kStringSize] = '\0';
  EXPECT_STREQ(buf, "8c8e6dd9-1b5d-d4cc-989b-677d48fc5726");
}

}  // namespace aos::configuration::testing
