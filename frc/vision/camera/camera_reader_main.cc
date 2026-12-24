#include <optional>
#include <string>
#include <string_view>

#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"

#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "frc/constants/constants_sender_lib.h"
#include "frc/vision/camera/v4l2_reader.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/util/vision_util_lib.h"

ABSL_FLAG(std::string, config, "aos_config.json",
          "Path to the config file to use.");
ABSL_FLAG(std::string, channel, "/camera", "What camera channel to use.");
ABSL_FLAG(std::string, viddevice, "/dev/video0", "What video device to use.");
ABSL_FLAG(int32_t, exposure, -1,
          "Exposure time, in 100us increments; 0 implies auto exposure; -1 "
          "defers to the constants file.");

namespace frc::vision {
namespace {

bool HasCalibration(const CameraConstants &constants,
                    std::string_view node_name, int camera_number) {
  if (!constants.has_calibration()) {
    return false;
  }
  for (const calibration::CameraCalibration *calibration :
       *constants.calibration()) {
    if (calibration->node_name()->string_view() == node_name &&
        calibration->camera_number() == camera_number) {
      return true;
    }
  }
  return false;
}

}  // namespace

void CameraReaderMain() {
  aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));

  frc::constants::WaitForConstants<CameraConstants>(&config.message());

  aos::ShmEventLoop event_loop(&config.message());

  const frc::constants::ConstantsFetcher<CameraConstants> calibration_data(
      &event_loop);

  // The config renames /camera to /cameraN for each reader, so resolve the
  // channel the way the sender will to find N.
  const aos::Channel *const channel =
      event_loop.GetChannel<CameraImage>(absl::GetFlag(FLAGS_channel));
  ABSL_CHECK(channel != nullptr)
      << ": No CameraImage channel " << absl::GetFlag(FLAGS_channel);
  const std::optional<uint16_t> camera_number =
      CameraNumberFromChannel(channel->name()->str());
  ABSL_CHECK(camera_number.has_value())
      << ": Failed to parse camera number from "
      << channel->name()->string_view();

  // A camera with no calibration in the constants isn't on this robot, so
  // don't touch the device.  Starter restarts autorestart apps even when they
  // exit cleanly, so stay up and do nothing rather than exiting.  A camera
  // that is calibrated but unplugged still fails loudly when opened below.
  const std::string_view node_name = event_loop.node()->name()->string_view();
  if (!HasCalibration(calibration_data.constants(), node_name,
                      camera_number.value())) {
    ABSL_LOG(INFO) << "No calibration for camera " << camera_number.value()
                   << " on " << node_name
                   << ", so it isn't on this robot.  Idling.";
    event_loop.Run();
    return;
  }

  ABSL_CHECK(calibration_data.constants().has_default_camera_stream_settings())
      << ": Must provide camera stream settings for camera initialization.";

  const CameraStreamSettings *const stream_settings =
      calibration_data.constants().default_camera_stream_settings();

  uint32_t last_exposure = stream_settings->exposure_100us();
  uint32_t last_gain = stream_settings->gain();

  MjpegV4L2Reader v4l2_reader(&event_loop, event_loop.aio(),
                              absl::GetFlag(FLAGS_viddevice),
                              absl::GetFlag(FLAGS_channel), stream_settings);
  // If the exposure flag is set to override the constants, use it.
  const int32_t exposure_flag = absl::GetFlag(FLAGS_exposure);
  if (exposure_flag >= 0) {
    if (exposure_flag > 0) {
      ABSL_LOG(INFO)
          << "Setting camera to Manual Exposure mode with exposure = "
          << exposure_flag << " or "
          << static_cast<double>(exposure_flag) / 10.0 << " ms";
      v4l2_reader.SetExposure(exposure_flag);
    } else {
      ABSL_LOG(INFO) << "Setting camera to use Auto Exposure";
      v4l2_reader.UseAutoExposure();
    }
  }

  event_loop.MakeWatcher("/camera", [&v4l2_reader, &last_exposure, &last_gain](
                                        const CameraStreamSettings &settings) {
    if (settings.has_exposure_100us() &&
        settings.exposure_100us() != last_exposure) {
      v4l2_reader.SetExposure(settings.exposure_100us());
      last_exposure = settings.exposure_100us();
    }

    if (settings.has_gain() && last_gain != settings.gain()) {
      v4l2_reader.SetGain(settings.gain());
      last_gain = settings.gain();
    }
  });

  event_loop.Run();
}

}  // namespace frc::vision

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  frc::vision::CameraReaderMain();
}
