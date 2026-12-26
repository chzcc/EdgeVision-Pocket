#pragma once

#include <array>
#include <optional>
#include <string>
#include <utility>

namespace pocket::calibration {

struct Point2d {
    double x{};
    double y{};
};

struct CameraIntrinsics {
    int width{};
    int height{};
    double fx{};
    double fy{};
    double cx{};
    double cy{};
    std::array<double, 5> dist{};  // k1, k2, p1, p2, k3
    std::string calibration_id;
    bool rotate_180{false};
    bool mirror_x{false};
};

struct AxisDirection {
    int yaw_sign{0};
    int pitch_sign{0};
};

struct AngularError {
    double yaw_deg{};
    double pitch_deg{};
};

class CameraModel {
public:
    explicit CameraModel(CameraIntrinsics intrinsics = {}, AxisDirection direction = {})
        : intrinsics_(std::move(intrinsics)), direction_(direction) {}

    bool is_valid() const;
    const std::string& calibration_id() const { return intrinsics_.calibration_id; }
    std::optional<Point2d> project_normalized(double x_n, double y_n) const;
    std::optional<Point2d> undistort_pixel(double u, double v) const;
    std::optional<AngularError> compute_angular_error(Point2d target_px, Point2d ref_px,
                                                      double roll_rad = 0.0) const;

private:
    Point2d orient(Point2d pixel) const;
    CameraIntrinsics intrinsics_;
    AxisDirection direction_;
};

}  // namespace pocket::calibration
