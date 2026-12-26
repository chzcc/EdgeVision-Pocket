#include "calibration/camera_model.hpp"

#include <algorithm>
#include <cmath>

namespace pocket::calibration {
namespace {

bool finite(Point2d p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
}

bool valid_sign(int sign) {
    return sign == -1 || sign == 1;
}

struct Distortion {
    Point2d point;
    double xx;
    double xy;
    double yy;
};

// Brown-Conrady mapping and its symmetric Jacobian for Newton inversion.
Distortion distort(Point2d p, const std::array<double, 5>& coefficients) {
    const auto& [k1, k2, p1, p2, k3] = coefficients;
    const auto [x, y] = p;
    const double r2 = x*x + y*y;
    const double radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
    const double slope = 2 * (k1 + r2 * (2*k2 + 3*k3*r2));
    return {{x*radial + 2*p1*x*y + p2*(r2 + 2*x*x),
             y*radial + p1*(r2 + 2*y*y) + 2*p2*x*y},
            radial + slope*x*x + 2*p1*y + 6*p2*x,
            slope*x*y + 2*p1*x + 2*p2*y,
            radial + slope*y*y + 6*p1*y + 2*p2*x};
}

}  // namespace

bool CameraModel::is_valid() const {
    const auto& c = intrinsics_;
    return c.width > 0 && c.height > 0 && c.fx > 0 && c.fy > 0 &&
           finite({c.fx, c.fy}) && finite({c.cx, c.cy}) && !c.calibration_id.empty() &&
           std::all_of(c.dist.begin(), c.dist.end(), [](double v) { return std::isfinite(v); }) &&
           valid_sign(direction_.yaw_sign) && valid_sign(direction_.pitch_sign);
}

Point2d CameraModel::orient(Point2d pixel) const {
    const auto& c = intrinsics_;
    if (c.rotate_180 != c.mirror_x) pixel.x = c.width - 1 - pixel.x;
    if (c.rotate_180) pixel.y = c.height - 1 - pixel.y;
    return pixel;
}

std::optional<Point2d> CameraModel::project_normalized(double x_n, double y_n) const {
    if (!is_valid() || !finite({x_n, y_n})) return std::nullopt;
    const auto& c = intrinsics_;
    const auto p = distort({x_n, y_n}, c.dist).point;
    const auto pixel = orient({p.x*c.fx + c.cx, p.y*c.fy + c.cy});
    if (!finite(pixel)) return std::nullopt;
    return pixel;
}

std::optional<Point2d> CameraModel::undistort_pixel(double u, double v) const {
    if (!is_valid() || !finite({u, v})) return std::nullopt;
    const auto& c = intrinsics_;
    const auto pixel = orient({u, v});
    const Point2d target{(pixel.x - c.cx)/c.fx, (pixel.y - c.cy)/c.fy};
    Point2d estimate = target;
    for (int step = 0; step <= 12; ++step) {
        if (!finite(estimate)) return std::nullopt;
        const auto d = distort(estimate, c.dist);
        const double det = d.xx*d.yy - d.xy*d.xy;
        if (!finite(d.point) || !std::isfinite(det) || det <= 1e-12 || d.xx <= 0)
            return std::nullopt;
        const double dx = d.point.x - target.x;
        const double dy = d.point.y - target.y;
        if (std::hypot(dx, dy) <= 1e-9) return estimate;
        if (step == 12) break;
        estimate.x -= (d.yy*dx - d.xy*dy) / det;
        estimate.y -= (d.xx*dy - d.xy*dx) / det;
    }
    return std::nullopt;
}

std::optional<AngularError> CameraModel::compute_angular_error(
    Point2d target_px, Point2d ref_px, double roll_rad) const {
    if (!std::isfinite(roll_rad)) return std::nullopt;
    const auto target = undistort_pixel(target_px.x, target_px.y);
    const auto ref = undistort_pixel(ref_px.x, ref_px.y);
    if (!target || !ref) return std::nullopt;
    const double h = std::atan2(target->x, 1.0) - std::atan2(ref->x, 1.0);
    const double v = std::atan2(target->y, 1.0) - std::atan2(ref->y, 1.0);
    const double c = std::cos(roll_rad);
    const double s = std::sin(roll_rad);
    const double degrees = 180.0 / std::acos(-1.0);
    return AngularError{direction_.yaw_sign * degrees * (c*h + s*v),
                        direction_.pitch_sign * degrees * (c*v - s*h)};
}

}  // namespace pocket::calibration
