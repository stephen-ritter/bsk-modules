#include "targetShape.h"

#include <algorithm>
#include <cmath>
#include <limits>

void TargetShape::addBox(const Eigen::Vector3d& center, const Eigen::Vector3d& size)
{
    this->boxes.push_back({center, 0.5 * size});
    this->reach = std::max(this->reach, (center.cwiseAbs() + 0.5 * size).norm());
}

TargetShape::Distance TargetShape::toBox(const Box& box, const Eigen::Vector3d& point)
{
    const Eigen::Vector3d from = point - box.center;
    const Eigen::Vector3d over = from.cwiseAbs() - box.half;
    Eigen::Vector3d side;
    for (int k = 0; k < 3; k++) {
        side[k] = from[k] < 0.0 ? -1.0 : 1.0;
    }
    const Eigen::Vector3d outside = over.cwiseMax(0.0);
    const double away = outside.norm();
    if (away > 0.0) {
        return {away, outside.cwiseProduct(side) / away};
    }
    int nearest = 0;
    const double inside = over.maxCoeff(&nearest);
    return {inside, side[nearest] * Eigen::Vector3d::Unit(nearest)};
}

TargetShape::Distance TargetShape::distance(const Eigen::Vector3d& point) const
{
    Distance least{std::numeric_limits<double>::infinity(), Eigen::Vector3d::Zero()};
    for (const auto& box : this->boxes) {
        const Distance to = toBox(box, point);
        if (to.value < least.value) {
            least = to;
        }
    }
    return least;
}

bool TargetShape::crosses(const Box& box,
                          const Eigen::Vector3d& origin,
                          const Eigen::Vector3d& direction,
                          double& enter,
                          double& leave,
                          int& face)
{
    enter = 0.0;
    face = 0;
    leave = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 3; k++) {
        const double from = origin[k] - box.center[k];
        if (std::abs(direction[k]) < 1e-12) {
            if (std::abs(from) > box.half[k]) {
                return false;
            }
            continue;
        }
        const double a = (-box.half[k] - from) / direction[k];
        const double b = (box.half[k] - from) / direction[k];
        if (std::min(a, b) > enter) {
            enter = std::min(a, b);
            face = k;
        }
        leave = std::min(leave, std::max(a, b));
    }
    return enter < leave;
}

double TargetShape::cast(const Eigen::Vector3d& origin,
                         const Eigen::Vector3d& direction,
                         Eigen::Vector3d* normal) const
{
    double first = -1.0;
    for (const auto& box : this->boxes) {
        double enter = 0.0;
        double leave = 0.0;
        int face = 0;
        if (crosses(box, origin, direction, enter, leave, face) &&
            (first < 0.0 || enter < first)) {
            first = enter;
            if (normal != nullptr) {
                *normal = (direction[face] > 0.0 ? -1.0 : 1.0) * Eigen::Vector3d::Unit(face);
            }
        }
    }
    return first;
}

double TargetShape::closest(const Box& box,
                            const Eigen::Vector3d& origin,
                            const Eigen::Vector3d& direction,
                            double low,
                            double high)
{
    // Distance to one box is convex along a ray.
    for (int k = 0; k < 24; k++) {
        const double third = (high - low) / 3.0;
        const double a = toBox(box, origin + (low + third) * direction).value;
        const double b = toBox(box, origin + (high - third) * direction).value;
        (a < b ? high : low) = a < b ? high - third : low + third;
    }
    return 0.5 * (low + high);
}

double TargetShape::clearance(const Eigen::Vector3d& origin,
                              const Eigen::Vector3d& direction,
                              Eigen::Vector3d& gradient,
                              double& along) const
{
    double least = std::numeric_limits<double>::infinity();
    const double middle = -origin.dot(direction);
    for (const auto& box : this->boxes) {
        const double at =
          closest(box, origin, direction, std::max(0.0, middle - this->reach), middle + this->reach);
        const Distance to = toBox(box, origin + at * direction);
        if (to.value < least) {
            least = to.value;
            gradient = to.gradient;
            along = at;
        }
    }
    return least;
}

TargetShape::Passage TargetShape::passage(const Eigen::Vector3d& origin,
                                          const Eigen::Vector3d& direction,
                                          double length) const
{
    Passage deepest{0.0, 0.0};
    for (const auto& box : this->boxes) {
        double low = 0.0;
        double high = 0.0;
        int face = 0;
        if (!crosses(box, origin, direction, low, high, face) || low >= length) {
            continue;
        }
        const double along = closest(box, origin, direction, low, std::min(high, length));
        const double depth = toBox(box, origin + along * direction).value;
        if (depth < deepest.depth) {
            deepest = {depth, along};
        }
    }
    return deepest;
}

std::vector<Eigen::Matrix3d> TargetShape::lookAlikes(double tolerance) const
{
    std::vector<Eigen::Matrix3d> found{Eigen::Matrix3d::Identity()};
    const Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();
    for (int x = 0; x < 3; x++) {
        for (int y = 0; y < 3; y++) {
            for (int signs = 0; x != y && signs < 4; signs++) {
                Eigen::Matrix3d turn;
                turn.col(0) = (signs & 1 ? -1.0 : 1.0) * axes.col(x);
                turn.col(1) = (signs & 2 ? -1.0 : 1.0) * axes.col(y);
                turn.col(2) = turn.col(0).cross(turn.col(1));
                const bool same = std::all_of(
                  this->boxes.begin(), this->boxes.end(), [&](const Box& box) {
                      const Eigen::Vector3d center = turn * box.center;
                      const Eigen::Vector3d half = (turn * box.half).cwiseAbs();
                      return std::any_of(
                        this->boxes.begin(), this->boxes.end(), [&](const Box& other) {
                            return (other.center - center).norm() <= tolerance &&
                                   (other.half - half).norm() <= tolerance;
                        });
                  });
                if (same && !turn.isIdentity()) {
                    found.push_back(turn);
                }
            }
        }
    }
    return found;
}
