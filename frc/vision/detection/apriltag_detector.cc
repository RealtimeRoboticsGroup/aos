#include <optional>
#include <string>
#include <string_view>

#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"

#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "frc/orin/gpu_apriltag.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/util/vision_util_lib.h"

ABSL_FLAG(std::string, channel, "/camera", "Channel name");
ABSL_FLAG(std::string, config, "aos_config.json",
          "Path to the config file to use.");

ABSL_FLAG(uint32_t, width, 0,
          "Width of the image in pixels. Set to zero to use values from the "
          "constants channel.");
ABSL_FLAG(uint32_t, height, 0,
          "Height of the image in pixels. Set to zero to use values from the "
          "constants channel.");

namespace frc::vision {
// Returns the calibration for camera_number on node_name, or nullptr if the
// constants have none, which means that camera isn't on this robot.
const calibration::CameraCalibration *FindCameraCalibration(
    const CameraConstants &calibration_data, std::string_view node_name,
    int camera_number) {
  ABSL_CHECK(calibration_data.has_calibration());
  for (const calibration::CameraCalibration *candidate :
       *calibration_data.calibration()) {
    if (candidate->node_name()->string_view() != node_name ||
        candidate->camera_number() != camera_number) {
      continue;
    }
    return candidate;
  }
  return nullptr;
}

void GpuApriltagDetector() {
  aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));

  frc::constants::WaitForConstants<CameraConstants>(&config.message());

  aos::ShmEventLoop event_loop(&config.message());

  const frc::constants::ConstantsFetcher<CameraConstants> calibration_data(
      &event_loop);

  const std::optional<uint16_t> camera_id =
      CameraNumberFromChannel(absl::GetFlag(FLAGS_channel));
  ABSL_CHECK(camera_id.has_value()) << ": Failed to parse camera number from "
                                    << absl::GetFlag(FLAGS_channel);
  const frc::vision::calibration::CameraCalibration *calibration =
      FindCameraCalibration(calibration_data.constants(),
                            event_loop.node()->name()->string_view(),
                            camera_id.value());
  if (calibration == nullptr) {
    // Starter restarts autorestart apps even when they exit cleanly, so stay
    // up and do nothing rather than exiting.
    ABSL_LOG(INFO) << "No calibration for camera " << camera_id.value()
                   << " on " << event_loop.node()->name()->string_view()
                   << ", so it isn't on this robot.  Idling.";
    event_loop.Run();
    return;
  }

  ABSL_CHECK(calibration_data.constants().has_default_camera_stream_settings())
      << ": Must provide camera stream settings for image width/height.";

  const CameraStreamSettings *const stream_settings =
      calibration_data.constants().default_camera_stream_settings();

  frc::apriltag::ApriltagDetector detector(
      &event_loop, absl::GetFlag(FLAGS_channel), calibration,
      absl::GetFlag(FLAGS_width) > 0 ? absl::GetFlag(FLAGS_width)
                                     : stream_settings->image_width(),
      absl::GetFlag(FLAGS_height) > 0 ? absl::GetFlag(FLAGS_height)
                                      : stream_settings->image_height());

  detector.PinMemory(&event_loop);

  // TODO(austin): Figure out our core pinning strategy.
  // event_loop.SetRuntimeAffinity(aos::MakeCpusetFromCpus({5}));

  ABSL_LOG(INFO) << "Setting scheduler priority";
  struct sched_param param;
  param.sched_priority = 21;
  ABSL_PCHECK(sched_setscheduler(0, SCHED_FIFO, &param) == 0);

  ABSL_LOG(INFO) << "Running event loop";
  // TODO(austin): Pre-warm it...
  event_loop.Run();
}

}  // namespace frc::vision

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  frc::vision::GpuApriltagDetector();

  return 0;
}
