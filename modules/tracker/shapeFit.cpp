#include "shapeFit.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr size_t FIT_RETURNS = 500;
constexpr size_t FIT_PASSES = 500;
constexpr size_t FIT_EDGES = 200;
constexpr size_t SCORE_BEAMS = 4000;
constexpr size_t ROUGH_BEAMS = 250;
constexpr int ATTITUDES = 400;
constexpr size_t REFINED = 12;

Eigen::Matrix3d turned(const Eigen::Vector3d& by)
{
    const double angle = by.norm();
    if (angle < 1e-12) {
        return Eigen::Matrix3d::Identity();
    }
    return Eigen::AngleAxisd(angle, by / angle).toRotationMatrix();
}

/*! Attitude ``k`` of ``ATTITUDES`` spread evenly over all of them (a super-Fibonacci spiral). */
Eigen::Matrix3d spread(int k)
{
    const double s = k + 0.5;
    const double t = s / ATTITUDES;
    const double a = 2.0 * M_PI * s / std::sqrt(2.0);
    const double b = 2.0 * M_PI * s / 1.533751168755204288118041;
    const double r = std::sqrt(t);
    const double q = std::sqrt(1.0 - t);
    return Eigen::Quaterniond(q * std::cos(b), r * std::sin(a), r * std::cos(a), q * std::sin(b))
      .toRotationMatrix();
}

size_t stride(size_t count, size_t most)
{
    return std::max<size_t>(1, (count + most - 1) / most);
}

} // namespace

ShapeFit::ShapeFit(const TargetShape& target,
                   const std::vector<Beam>& scan,
                   size_t columns,
                   double rangeNoise)
  : shape(target), noise(rangeNoise)
{
    for (const auto& beam : scan) {
        if (beam.target) {
            this->middle += beam.range * beam.direction;
            this->returns.push_back(0);
        }
    }
    if (this->returns.empty()) {
        return;
    }
    this->middle /= static_cast<double>(this->returns.size());
    this->returns.clear();
    // Beams that cannot touch the shape wherever the fit moves it are left out.
    const double distance = this->middle.norm();
    const double wide = 2.5 * this->shape.radius();
    const double least = distance > wide ? std::sqrt(1.0 - std::pow(wide / distance, 2)) : -1.0;
    const Eigen::Vector3d toward = this->middle / distance;
    for (const auto& beam : scan) {
        if (beam.target || beam.direction.dot(toward) > least) {
            (beam.target ? this->returns : this->passes).push_back(this->beams.size());
            this->beams.push_back(beam);
        }
    }
    double nearest = 1.0;
    const Eigen::Vector3d& one = this->beams[this->returns[this->returns.size() / 2]].direction;
    for (const auto& beam : this->beams) {
        const double apart = (beam.direction - one).norm();
        if (apart > 1e-9) {
            nearest = std::min(nearest, apart);
        }
    }
    this->spacing = nearest;

    const auto outline = [&](const Beam& a, const Beam& b) {
        const Beam& in = a.target ? a : b;
        const Beam& out = a.target ? b : a;
        // Something nearer than the target hides where its outline is.
        if (in.target && !out.target && (out.range <= 0.0 || out.range > in.range)) {
            this->edges.emplace_back(in.direction, out.direction);
        }
    };
    for (size_t k = 0; columns > 1 && k < scan.size(); k++) {
        if ((k + 1) % columns != 0) {
            outline(scan[k], scan[k + 1]);
        }
        if (k + columns < scan.size()) {
            outline(scan[k], scan[k + columns]);
        }
    }
}

/*! How far the pose's outline lies from midway between two beams.
 *  False if it is nowhere near them. */
bool ShapeFit::edge(const ShapePose& pose, const Eigen::Vector3d& inside,
                    const Eigen::Vector3d& outside, double& off, Eigen::Vector3d& gradient_T,
                    Eigen::Vector3d& point_S) const
{
    constexpr double FAR = 16.0;
    const Eigen::Matrix3d dcm_TS = pose.dcm_ST.transpose();
    const Eigen::Vector3d origin = -(dcm_TS * pose.center);
    const Eigen::Vector3d middle = 0.5 * (inside + outside);
    const Eigen::Vector3d step = outside - inside;
    const auto ray = [&](double steps) { return (middle + steps * step).normalized().eval(); };
    const auto meets = [&](double steps) {
        return this->shape.cast(origin, dcm_TS * ray(steps)) >= 0.0;
    };
    double along = 0.0;
    if (!meets(0.0)) {
        off = this->shape.clearance(origin, dcm_TS * ray(0.0), gradient_T, along);
        point_S = along * ray(0.0);
        return off > 0.0;
    }
    double in = 0.0;
    double out = 0.5;
    while (meets(out)) {
        in = out;
        out *= 2.0;
        if (out > FAR) {
            return false;
        }
    }
    for (int k = 0; k < 12; k++) {
        const double half = 0.5 * (in + out);
        (meets(half) ? in : out) = half;
    }
    const Eigen::Vector3d past = ray(out + 1e-3);
    if (this->shape.clearance(origin, dcm_TS * past, gradient_T, along) <= 0.0) {
        return false;
    }
    point_S = along * past;
    off = -out * along * std::max(0.0, step.dot(pose.dcm_ST * gradient_T));
    return true;
}

double ShapeFit::explained(const ShapePose& pose, size_t most) const
{
    const Eigen::Matrix3d dcm_TS = pose.dcm_ST.transpose();
    const Eigen::Vector3d origin = -(dcm_TS * pose.center);
    const double close = std::max(4.0 * this->noise, 0.06 * this->shape.radius());
    size_t right = 0;
    size_t wrong = 0;
    for (size_t k = 0; k < this->beams.size(); k += stride(this->beams.size(), most)) {
        const Beam& beam = this->beams[k];
        const double expected = this->shape.cast(origin, dcm_TS * beam.direction);
        if (beam.target) {
            const bool met = expected >= 0.0 && std::abs(expected - beam.range) < close;
            (met ? right : wrong)++;
        } else if (expected >= 0.0 &&
                   (beam.range <= 0.0 || beam.range > expected - this->shape.radius())) {
            // A return from well short of the shape is something in front of it.
            wrong++;
        }
    }
    const size_t all = right + wrong;
    return all > 0 ? static_cast<double>(right) / static_cast<double>(all) : 0.0;
}

ShapePose ShapeFit::refine(const ShapePose& start) const
{
    ShapePose pose = start;
    if (this->returns.empty()) {
        return pose;
    }
    const double radius = this->shape.radius();
    // An edge is known no better than the gap between two beams.
    const double across = 0.3 * this->spacing * this->middle.norm();
    const double sigma = std::max(std::hypot(this->noise, across), 1e-4 * radius);
    const double pointSigma = std::max(this->noise, 1e-4 * radius);
    const double edgeSigma = std::max(across, 1e-4 * radius);
    const size_t everyEdge = stride(this->edges.size(), FIT_EDGES);
    const size_t everyReturn = stride(this->returns.size(), FIT_RETURNS);
    const size_t everyPass = stride(this->passes.size(), FIT_PASSES);
    using Matrix6d = Eigen::Matrix<double, 6, 6>;
    using Vector6d = Eigen::Matrix<double, 6, 1>;

    Matrix6d normal;
    double error = 0.0;
    double weights = 0.0;
    const auto gather = [&](const ShapePose& at, double loose, Vector6d& push) {
        const Eigen::Matrix3d dcm_TS = at.dcm_ST.transpose();
        const Eigen::Vector3d origin = -(dcm_TS * at.center);
        normal.setZero();
        push.setZero();
        error = weights = 0.0;
        const auto add = [&](const Eigen::Vector3d& point_S, double value,
                             const Eigen::Vector3d& gradient_T, double known) {
            const Eigen::Vector3d gradient = at.dcm_ST * gradient_T;
            Vector6d row;
            row << -gradient, -(point_S - at.center).cross(gradient);
            const double ratio = value / loose;
            const double weight = 1.0 / std::pow((1.0 + ratio * ratio) * known, 2);
            normal += weight * row * row.transpose();
            push -= weight * value * row;
            error += weight * value * value;
            weights += weight * known * known;
        };
        for (size_t k = 0; k < this->returns.size(); k += everyReturn) {
            const Beam& beam = this->beams[this->returns[k]];
            const Eigen::Vector3d point = beam.range * beam.direction;
            // The surface the beam should meet, or the nearest one when that is elsewhere: on a
            // thin part, noise alone puts a return nearer to the far side.
            Eigen::Vector3d normal_T;
            const Eigen::Vector3d beam_T = dcm_TS * beam.direction;
            const double expected = this->shape.cast(origin, beam_T, &normal_T);
            if (expected >= 0.0 && std::abs(beam.range - expected) < loose) {
                add(point, (beam.range - expected) * normal_T.dot(beam_T), normal_T,
                    pointSigma);
            } else {
                const auto to = this->shape.distance(dcm_TS * (point - at.center));
                add(point, to.value, to.gradient, sigma);
            }
        }
        for (size_t k = 0; k < this->passes.size(); k += everyPass) {
            const Beam& beam = this->beams[this->passes[k]];
            const double length = beam.range > 0.0 ? beam.range : 1e12;
            const auto through = this->shape.passage(origin, dcm_TS * beam.direction, length);
            if (through.depth < 0.0) {
                const Eigen::Vector3d point = through.along * beam.direction;
                add(point, through.depth,
                    this->shape.distance(dcm_TS * (point - at.center)).gradient, sigma);
            }
        }
        for (size_t k = 0; k < this->edges.size(); k += everyEdge) {
            double off = 0.0;
            Eigen::Vector3d gradient_T;
            Eigen::Vector3d point;
            const auto& [in, out] = this->edges[k];
            if (this->edge(at, in, out, off, gradient_T, point)) {
                add(point, off, gradient_T, edgeSigma);
            }
        }
    };

    // Far returns count at first and are let go as the pose settles.
    double loose = 0.5 * radius;
    const double tight = std::max(3.0 * sigma, 0.02 * radius);
    Matrix6d weak = Matrix6d::Zero();
    weak.diagonal() << Eigen::Vector3d::Constant(1.0 / (radius * radius)), Eigen::Vector3d::Ones();
    for (int step = 0; step < 40; step++) {
        Vector6d push;
        gather(pose, loose, push);
        const Matrix6d held = normal + weak;
        Vector6d move = held.ldlt().solve(push);
        move *= std::min(1.0, 0.5 * radius / std::max(move.head<3>().norm(), 1e-12));
        move *= std::min(1.0, 0.4 / std::max(move.tail<3>().norm(), 1e-12));
        pose.center += move.head<3>();
        pose.dcm_ST = turned(move.tail<3>()) * pose.dcm_ST;
        const bool settled = loose <= tight && move.head<3>().norm() < 1e-5 * radius &&
                             move.tail<3>().norm() < 1e-5;
        if (settled) {
            break;
        }
        loose = std::max(tight, 0.7 * loose);
    }
    Vector6d push;
    gather(pose, tight, push);
    const double spread = std::max(1.0, error / std::max(weights, 1.0));
    const Matrix6d known = normal / spread + weak;
    const Matrix6d unsure = known.inverse();
    pose.covariance = unsure.topLeftCorner<3, 3>();
    // Edges along the beam grid limit the attitude as they do the center.
    pose.turnCovariance = unsure.bottomRightCorner<3, 3>() +
                          std::pow(across / radius, 2) * Eigen::Matrix3d::Identity();
    // A straight edge along the beam grid falls between the same two columns all its length, so
    // its many beams place it no better than one does.
    const Eigen::Vector3d line = pose.center.normalized();
    pose.covariance += across * across * (Eigen::Matrix3d::Identity() - line * line.transpose());
    pose.quality = this->explained(pose, SCORE_BEAMS);
    return pose;
}

/*! Where the center lies if the target has this attitude: behind the middle of its visible side. */
Eigen::Vector3d ShapeFit::placed(const Eigen::Matrix3d& dcm_ST) const
{
    Eigen::Vector3d center = this->middle;
    const Eigen::Matrix3d dcm_TS = dcm_ST.transpose();
    for (int pass = 0; pass < 2; pass++) {
        Eigen::Vector3d seen = Eigen::Vector3d::Zero();
        int count = 0;
        const Eigen::Vector3d origin = -(dcm_TS * center);
        for (size_t k = 0; k < this->beams.size(); k += stride(this->beams.size(), ROUGH_BEAMS)) {
            const double range = this->shape.cast(origin, dcm_TS * this->beams[k].direction);
            if (range >= 0.0) {
                seen += range * this->beams[k].direction;
                count++;
            }
        }
        if (count == 0) {
            break;
        }
        center += this->middle - seen / count;
    }
    return center;
}

ShapePose ShapeFit::settle(const ShapePose& pose) const
{
    constexpr double PLAIN = 0.985;
    constexpr double ASIDE = 0.06; // [rad]
    ShapePose best = pose;
    for (int axis = 0; axis < 3 && best.quality < PLAIN; axis++) {
        for (const double by : {ASIDE, -ASIDE}) {
            ShapePose start = pose;
            start.dcm_ST = pose.dcm_ST * turned(by * Eigen::Vector3d::Unit(axis));
            const ShapePose tried = this->refine(start);
            if (tried.quality > best.quality) {
                best = tried;
            }
        }
    }
    return best;
}

ShapePose ShapeFit::from(const Eigen::Matrix3d& dcm_ST) const
{
    ShapePose start;
    if (this->returns.empty()) {
        return start;
    }
    start.dcm_ST = dcm_ST;
    start.center = this->placed(dcm_ST);
    return this->settle(this->refine(start));
}

ShapePose ShapeFit::search() const
{
    ShapePose best;
    if (this->returns.empty()) {
        return best;
    }
    std::vector<std::pair<double, int>> order;
    std::vector<ShapePose> starts(ATTITUDES);
    for (int k = 0; k < ATTITUDES; k++) {
        starts[k].dcm_ST = spread(k);
        starts[k].center = this->placed(starts[k].dcm_ST);
        order.emplace_back(-this->explained(starts[k], ROUGH_BEAMS), k);
    }
    std::sort(order.begin(), order.end());
    for (size_t k = 0; k < REFINED; k++) {
        const ShapePose tried = this->refine(starts[order[k].second]);
        if (tried.quality > best.quality) {
            best = tried;
        }
    }
    return this->settle(best);
}
