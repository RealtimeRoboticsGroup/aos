#include "Eigen/Dense"
#include "Eigen/Geometry"
#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"

#include "aos/configuration.h"
#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "frc/constants/constants_sender_lib.h"
#include "frc/control_loops/drivetrain/localization/localizer_output_generated.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/coral_detection_static.h"
#include "frc/vision/game_piece_locations_static.h"

ABSL_FLAG(std::string, config, "aos_config.json",
          "File path of aos configuration");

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

class GamePieceMapper {
 public:
  GamePieceMapper(aos::EventLoop *event_loop)
      : event_loop_(event_loop),
        game_piece_locations_sender_(
            event_loop->MakeSender<frc::vision::GamePieceLocationsStatic>(
                "/camera1/coral")),
        calibration_data_(event_loop),
        localizer_output_fetcher_(
            event_loop_->MakeFetcher<frc::controls::LocalizerOutput>(
                "/localizer")) {
    const calibration::CameraCalibration *calibration =
        FindCameraCalibration(calibration_data_.constants(),
                              event_loop->node()->name()->string_view(), 1);
    if (calibration == nullptr) {
      // Without camera 1 there are no game piece detections to map.  Starter
      // restarts autorestart apps even when they exit cleanly, so stay up and
      // do nothing rather than exiting.
      ABSL_LOG(INFO) << "No calibration for camera 1, so it isn't on this "
                        "robot.  Idling.";
      return;
    }
    ABSL_CHECK(calibration->has_fixed_extrinsics());
    ABSL_CHECK(calibration->fixed_extrinsics()->has_data());
    ABSL_CHECK_EQ(calibration->fixed_extrinsics()->data()->size(), 16u);
    camera_calibration_ = calibration;

    event_loop_->MakeWatcher(
        "/camera1/coral",
        [this](const frc::vision::BoundingBoxes &bounding_boxes) {
          BoundingBoxes(bounding_boxes);
        });
  }

  void BoundingBoxes(const frc::vision::BoundingBoxes &bounding_boxes) {
    const Eigen::Matrix<double, 4, 4> camera_to_robot_matrix =
        Eigen::Map<const Eigen::Matrix<float, 4, 4, Eigen::RowMajor>>(
            camera_calibration_->fixed_extrinsics()->data()->data())
            .cast<double>();

    Eigen::Matrix<double, 3, 3> intrinsics =
        Eigen::Map<const Eigen::Matrix<float, 3, 3, Eigen::RowMajor>>(
            camera_calibration_->intrinsics()->data())
            .cast<double>();

    const Eigen::Matrix<double, 3, 4> camera_projective_transform =
        (Eigen::Matrix<double, 3, 4>() << 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0)
            .finished();

    Eigen::Affine3d camera_to_robot;
    camera_to_robot.matrix() = camera_to_robot_matrix;

    localizer_output_fetcher_.Fetch();
    if (localizer_output_fetcher_.get() == nullptr) {
      return;
    }

    if (!bounding_boxes.has_boxes()) return;

    double x = localizer_output_fetcher_->x();
    double y = localizer_output_fetcher_->y();
    double theta = localizer_output_fetcher_->theta();

    const Eigen::Affine3d robot_to_field =
        Eigen::Translation3d(Eigen::Vector3d(x, y, 0.0)) *
        Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ());

    const Eigen::Affine3d camera_to_field = robot_to_field * camera_to_robot;
    const Eigen::Affine3d field_to_camera = camera_to_field.inverse();

    ABSL_VLOG(1) << bounding_boxes.has_boxes();

    Eigen::Matrix<double, 3, 4> field_to_pixel =
        intrinsics * camera_projective_transform *
        (field_to_camera * Eigen::Translation3d(Eigen::Vector3d(0, 0, 0.05)))
            .matrix();

    Eigen::Matrix<double, 3, 3> field_to_pixel_xys;
    field_to_pixel_xys.block<3, 2>(0, 0) = field_to_pixel.block<3, 2>(0, 0);
    field_to_pixel_xys.block<3, 1>(0, 2) = field_to_pixel.block<3, 1>(0, 3);

    {
      aos::Sender<frc::vision::GamePieceLocationsStatic>::StaticBuilder
          builder = game_piece_locations_sender_.MakeStaticBuilder();
      auto locations = builder->add_locations();
      ABSL_CHECK(locations->reserve(bounding_boxes.boxes()->size()));
      for (const frc::vision::BoundingBox *box : *bounding_boxes.boxes()) {
        float u0 = box->x0();
        float v0 = box->y0();

        float uc = box->x0() + box->width() / 2.0;
        float vc = box->y0() + box->height() / 2.0;

        float u1 = box->x0() + box->width();
        float v1 = box->y0() + box->height();

        Eigen::Matrix<double, 3, 1> xys0 =
            field_to_pixel_xys.inverse() * Eigen::Vector3d(u0, v0, 1.0);
        Eigen::Matrix<double, 3, 1> xysc =
            field_to_pixel_xys.inverse() * Eigen::Vector3d(uc, vc, 1.0);
        Eigen::Matrix<double, 3, 1> xys1 =
            field_to_pixel_xys.inverse() * Eigen::Vector3d(u1, v1, 1.0);

        ABSL_VLOG(1) << "xys0: " << xys0.transpose()
                     << " xysc: " << xysc.transpose()
                     << " xys1: " << xys1.transpose();

        ABSL_VLOG(1) << "Center: " << uc << ", " << vc;

        Eigen::Vector3d xy0 = xys0 / xys0.z();
        Eigen::Vector3d xyc = xysc / xysc.z();
        Eigen::Vector3d xy1 = xys1 / xys1.z();

        // TODO(austin): Do the behind us calc...

        ABSL_VLOG(1) << "xy0: " << xy0.transpose()
                     << " xyc: " << xyc.transpose()
                     << " xy1: " << xy1.transpose();
        frc::vision::GamePieceLocationStatic *location_static =
            locations->emplace_back();
        location_static->set_class_id(box->class_id());
        location_static->set_confidence(box->confidence());
        location_static->set_x(xyc.x());
        location_static->set_y(xyc.y());
        location_static->set_width(xy1.x() - xy0.x());
        location_static->set_height(xy1.y() - xy0.y());
      }
      builder.CheckOk(builder.Send());
    }
  }

 private:
  aos::EventLoop *event_loop_;

  aos::Sender<frc::vision::GamePieceLocationsStatic>
      game_piece_locations_sender_;
  const calibration::CameraCalibration *camera_calibration_ = nullptr;

  const frc::constants::ConstantsFetcher<CameraConstants> calibration_data_;

  aos::Fetcher<frc::controls::LocalizerOutput> localizer_output_fetcher_;
};

void Main() {
  aos::FlatbufferDetachedBuffer<aos::Configuration> config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));

  frc::constants::WaitForConstants<CameraConstants>(&config.message());

  aos::ShmEventLoop event_loop(&config.message());
  event_loop.SetRuntimeRealtimePriority(6);

  GamePieceMapper game_piece_mapper(&event_loop);

  event_loop.Run();
}

}  // namespace frc::vision

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);
  frc::vision::Main();
  return 0;
}
