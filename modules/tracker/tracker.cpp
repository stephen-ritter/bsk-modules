#include "tracker.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>

#include "architecture/utilities/avsEigenSupport.h"
#include "architecture/utilities/macroDefinitions.h"

namespace {

/*! Consecutive good fits away from the estimate that start it over. */
constexpr int REFUSED_MOST = 3;
/*! Scans from one search for a better fit nearby to the next. */
constexpr int SETTLE_EVERY = 10;
/*! Squared distance, in standard deviations, past which a measurement is refused. */
constexpr double REFUSE_PAST = 25.0;
/*! [m/s] speed uncertainty of a first measurement. */
constexpr double FIRST_SPEED = 0.5;
/*! [rad/s] body rate uncertainty of a first attitude. */
constexpr double FIRST_SPIN = 0.02;

Eigen::Vector3d vector(const double (&values)[3])
{
    return Eigen::Map<const Eigen::Vector3d>(values);
}

Eigen::Matrix3d turned(const Eigen::Vector3d& by)
{
    const double angle = by.norm();
    if (angle < 1e-12) {
        return Eigen::Matrix3d::Identity();
    }
    return Eigen::AngleAxisd(angle, by / angle).toRotationMatrix();
}

int marked(const std::vector<Beam>& beams)
{
    return static_cast<int>(
      std::count_if(beams.begin(), beams.end(), [](const Beam& beam) { return beam.target; }));
}

} // namespace

LidarTracker::LidarTracker()
  : r_SB_B(Eigen::Vector3d::Zero()),
    sigma_SB(Eigen::Vector3d::Zero()),
    mu(3.986004418e14),
    rangeNoiseStd(0.02),
    rangeNoiseRatio(0.0),
    shapeError(0.005),
    attitudeNoise(0.0),
    accelNoise(2.0e-5),
    thrustNoise(0.02),
    objectGap(0.5),
    minHits(12),
    findQuality(0.7),
    keepQuality(0.5),
    sigma_TH(Eigen::Vector3d::Zero()),
    spinNoise(1.0e-5),
    settledAngle(0.01),
    settledSpin(3.0e-4),
    maxCoast(30.0),
    dropAfter(300.0),
    settledSpeed(0.01)
{
}

void LidarTracker::Reset(uint64_t CurrentSimNanos)
{
    if (!this->scanInMsg.isLinked() || !this->attInMsg.isLinked() || !this->transInMsg.isLinked()) {
        this->bskLogger.bskError(
          "LidarTracker: scanInMsg, attInMsg and transInMsg must all be connected");
    }
    if (this->boxes.rows() == 0 || this->boxes.cols() != 6) {
        this->bskLogger.bskError(
          "LidarTracker: boxes needs a row of six numbers per box, its center then its size");
    }
    this->shape = TargetShape();
    for (Eigen::Index row = 0; row < this->boxes.rows(); row++) {
        const Eigen::Vector3d center = this->boxes.block<1, 3>(row, 0).transpose();
        const Eigen::Vector3d size = this->boxes.block<1, 3>(row, 3).transpose();
        if (size.minCoeff() <= 0.0) {
            this->bskLogger.bskError("LidarTracker: a box's size must be more than zero");
        }
        this->shape.addBox(center, size);
    }
    this->alike = this->shape.lookAlikes(this->shapeError);
    this->forget();
    this->lastScan = -1.0;
    this->lastNanos = CurrentSimNanos;
    this->lastGain_B = Eigen::Vector3d::Zero();
    if (this->transInMsg.isWritten()) {
        this->lastGain_B = vector(this->transInMsg().vehAccumDV);
    }
    this->write(CurrentSimNanos, this->transInMsg());
}

void LidarTracker::forget()
{
    this->tracking = false;
    this->state.setZero();
    this->covariance.setZero();
    this->spin_N.setZero();
    this->turning = false;
    this->held_NT.setIdentity();
    this->rate_N.setZero();
    this->turnCovariance.setZero();
    this->turnRefused = 0;
    this->followed = 0;
    this->quality = 0.0;
    this->lastHits = 0;
    this->refused = 0;
}

void LidarTracker::UpdateState(uint64_t CurrentSimNanos)
{
    const NavTransMsgPayload own = this->transInMsg();
    const NavAttMsgPayload attitude = this->attInMsg();
    const double now = static_cast<double>(CurrentSimNanos) * NANO2SEC;
    const double seconds = static_cast<double>(CurrentSimNanos - this->lastNanos) * NANO2SEC;
    this->lastNanos = CurrentSimNanos;

    // The accumulated change is in body axes.
    const Eigen::Vector3d gain_B = vector(own.vehAccumDV);
    const Eigen::Matrix3d dcm_NB = cArray2EigenMRPd(attitude.sigma_BN).toRotationMatrix();
    const Eigen::Vector3d gained_N = dcm_NB * (gain_B - this->lastGain_B);
    this->lastGain_B = gain_B;

    // The two vehicles are near enough to share a Hill frame.
    const Eigen::Vector3d up = vector(own.r_BN_N);
    const Eigen::Vector3d across = up.cross(vector(own.v_BN_N));
    if (across.norm() > 0.0) {
        Eigen::Matrix3d dcm_NH;
        dcm_NH << up.normalized(), across.cross(up).normalized(), across.normalized();
        this->meant_NT = dcm_NH * Eigen::MRPd(this->sigma_TH).toRotationMatrix();
    }

    if (this->tracking && seconds > 0.0) {
        this->carry(seconds, gained_N, vector(own.r_BN_N));
    }
    if (this->turning && seconds > 0.0) {
        this->held_NT = turned(this->rate_N * seconds) * this->held_NT;
        Matrix6d move = Matrix6d::Identity();
        move.topRightCorner<3, 3>() = seconds * Eigen::Matrix3d::Identity();
        Eigen::Matrix<double, 6, 3> drift;
        drift << 0.5 * seconds * seconds * Eigen::Matrix3d::Identity(),
          seconds * Eigen::Matrix3d::Identity();
        this->turnCovariance = move * this->turnCovariance * move.transpose() +
                               drift * drift.transpose() * (std::pow(this->spinNoise, 2) / seconds);
    }
    if (this->tracking && now - this->measuredTime > this->dropAfter) {
        this->forget();
    }
    if (this->scanInMsg.isWritten() && this->attInMsg.isWritten() &&
        this->transInMsg.isWritten()) {
        const LidarScanMsgPayload scan = this->scanInMsg();
        if (!scan.range.empty() && scan.scanTime > this->lastScan) {
            this->lastScan = scan.scanTime;
            this->take(scan, attitude, now);
        }
    }
    this->write(CurrentSimNanos, own);
}

/*! Move the estimate over ``seconds``, with the carrier's velocity change felt halfway. */
void LidarTracker::carry(double seconds, const Eigen::Vector3d& gained_N,
                         const Eigen::Vector3d& r_BN_N)
{
    const double distance = r_BN_N.norm();
    Eigen::Matrix3d tide = Eigen::Matrix3d::Zero();
    if (distance > 0.0) {
        const Eigen::Vector3d up = r_BN_N / distance;
        tide = this->mu / std::pow(distance, 3) *
               (3.0 * up * up.transpose() - Eigen::Matrix3d::Identity());
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(seconds - 1e-9)));
    const double dt = seconds / steps;
    Matrix6d move = Matrix6d::Identity();
    move.topLeftCorner<3, 3>() += 0.5 * dt * dt * tide;
    move.topRightCorner<3, 3>() = dt * (Eigen::Matrix3d::Identity() + dt * dt / 6.0 * tide);
    move.bottomLeftCorner<3, 3>() = dt * tide;
    move.bottomRightCorner<3, 3>() += 0.5 * dt * dt * tide;

    Eigen::Matrix<double, 6, 3> shove;
    shove << -0.5 * dt * Eigen::Matrix3d::Identity(), -Eigen::Matrix3d::Identity();
    const Vector6d push = shove * (gained_N / steps);
    Eigen::Matrix<double, 6, 3> drift;
    drift << 0.5 * dt * dt * Eigen::Matrix3d::Identity(), dt * Eigen::Matrix3d::Identity();
    // White over time: its velocity variance grows by accelNoise^2 each second.
    Matrix6d noise = drift * drift.transpose() * (this->accelNoise * this->accelNoise / dt);
    noise += push * push.transpose() * (this->thrustNoise * this->thrustNoise);
    // Nothing says when in the step the thrust came.
    const Eigen::Vector3d unsure = dt / std::sqrt(12.0) * gained_N / steps;
    noise.topLeftCorner<3, 3>() += unsure * unsure.transpose();
    for (int k = 0; k < steps; k++) {
        this->state = move * this->state + push;
        this->covariance = move * this->covariance * move.transpose() + noise;
    }
}

std::vector<Beam> LidarTracker::read(const LidarScanMsgPayload& scan) const
{
    std::vector<Beam> beams(scan.range.size());
    for (size_t k = 0; k < beams.size(); k++) {
        const double up = scan.elevation[k];
        const double across = scan.azimuth[k];
        beams[k].direction << std::cos(up) * std::cos(across), std::cos(up) * std::sin(across),
          std::sin(up);
        beams[k].range = scan.range[k];
        beams[k].target = false;
    }
    return beams;
}

/*! Groups of returns with no gap of ``objectGap`` inside one, the largest first. */
std::vector<std::vector<size_t>> LidarTracker::objects(const std::vector<Beam>& beams) const
{
    double farthest = 0.0;
    for (const auto& beam : beams) {
        farthest = std::max(farthest, beam.range);
    }
    // Beams spread apart with distance, and one surface must not fall to pieces.
    double apart = 1.0;
    for (size_t k = 1; k < beams.size(); k++) {
        const double gap = (beams[k].direction - beams[k - 1].direction).norm();
        apart = gap > 1e-9 ? std::min(apart, gap) : apart;
    }
    // Points in cells that touch are at most two cells apart.
    const double cell = std::max(0.5 * this->objectGap, 1.5 * apart * farthest);

    std::map<std::array<long, 3>, std::vector<size_t>> cells;
    for (size_t k = 0; k < beams.size(); k++) {
        if (beams[k].range > 0.0) {
            const Eigen::Vector3d at = beams[k].range * beams[k].direction / cell;
            cells[{std::lround(at[0]), std::lround(at[1]), std::lround(at[2])}].push_back(k);
        }
    }
    std::vector<std::vector<size_t>> found;
    while (!cells.empty()) {
        std::vector<size_t> members;
        std::vector<std::array<long, 3>> open{cells.begin()->first};
        while (!open.empty()) {
            const auto at = open.back();
            open.pop_back();
            const auto here = cells.find(at);
            if (here == cells.end()) {
                continue;
            }
            members.insert(members.end(), here->second.begin(), here->second.end());
            cells.erase(here);
            for (long a = -1; a <= 1; a++) {
                for (long b = -1; b <= 1; b++) {
                    for (long c = -1; c <= 1; c++) {
                        open.push_back({at[0] + a, at[1] + b, at[2] + c});
                    }
                }
            }
        }
        std::sort(members.begin(), members.end());
        found.push_back(members);
    }
    std::stable_sort(found.begin(), found.end(),
                     [](const auto& a, const auto& b) { return a.size() > b.size(); });
    return found;
}

/*! Fit the shape to the returns around where the target is expected: all of them, as something
 *  passing in front can split the target, then each object among them, as another may be near. */
ShapePose LidarTracker::follow(const std::vector<Beam>& beams, const Eigen::Vector3d& expected_S,
                               const Eigen::Matrix3d& dcm_NS, double scanTime, int& hits) const
{
    constexpr double PLAIN = 0.9;
    const double unsure = std::sqrt(this->covariance.diagonal().head<3>().maxCoeff());
    const double around = 1.1 * this->shape.radius() + 3.0 * unsure + 3.0 * this->rangeNoiseStd;
    std::vector<Beam> near = beams;
    for (auto& beam : near) {
        beam.target =
          beam.range > 0.0 && (beam.range * beam.direction - expected_S).norm() < around;
    }
    ShapePose best = this->hold(near, expected_S, dcm_NS, scanTime);
    hits = marked(near);
    if (best.quality >= PLAIN || hits < this->minHits) {
        return best;
    }
    for (const auto& group : this->objects(beams)) {
        std::vector<Beam> alone = beams;
        for (const size_t member : group) {
            alone[member].target = near[member].target;
        }
        const ShapePose tried = this->hold(alone, expected_S, dcm_NS, scanTime);
        if (tried.quality > best.quality) {
            best = tried;
            hits = marked(alone);
        }
    }
    return best;
}

/*! Fit the shape to the marked returns from the filtered attitude, and where that does not
 *  hold, from the last fitted one, turned on by its spin or not. */
ShapePose LidarTracker::hold(const std::vector<Beam>& beams, const Eigen::Vector3d& expected_S,
                             const Eigen::Matrix3d& dcm_NS, double scanTime) const
{
    ShapePose best;
    if (marked(beams) < this->minHits) {
        return best;
    }
    const double noise = std::hypot(this->rangeNoiseStd, this->rangeNoiseRatio * expected_S.norm());
    const ShapeFit fit(this->shape, beams, this->columns, noise);
    if (this->turning) {
        const double late = static_cast<double>(this->lastNanos) * NANO2SEC - scanTime;
        ShapePose start;
        start.center = expected_S;
        start.dcm_ST = dcm_NS.transpose() * turned(-late * this->rate_N) * this->held_NT;
        best = fit.refine(start);
        if (best.quality >= this->findQuality) {
            return this->followed % SETTLE_EVERY == 0 ? fit.settle(best) : best;
        }
    }
    const Eigen::Vector3d turn = this->spin_N * (scanTime - this->attitudeTime);
    for (const Eigen::Vector3d& by : {turn, Eigen::Vector3d(Eigen::Vector3d::Zero())}) {
        ShapePose start;
        start.center = expected_S;
        start.dcm_ST = dcm_NS.transpose() * turned(by) * this->dcm_NT;
        const ShapePose tried = fit.refine(start);
        if (tried.quality > best.quality) {
            best = tried;
        }
        if (this->spin_N.isZero()) {
            break;
        }
    }
    if (best.quality < this->keepQuality) {
        const ShapePose searched = fit.search();
        best = searched.quality > best.quality ? searched : best;
    }
    // A fit starts from the last one, so a scan now and then shows whether another is better.
    return this->followed % SETTLE_EVERY == 0 ? fit.settle(best) : best;
}

/*! Try the shape on each object of the scan; the best fit is the target. */
ShapePose LidarTracker::find(const std::vector<Beam>& beams, const Eigen::Matrix3d& meant_ST,
                             int& hits) const
{
    constexpr size_t TRIED = 5;
    constexpr double ALIKE = 0.05;
    ShapePose best;
    hits = 0;
    const auto groups = this->objects(beams);
    for (size_t k = 0; k < std::min(TRIED, groups.size()); k++) {
        if (static_cast<int>(groups[k].size()) < this->minHits) {
            break;
        }
        std::vector<Beam> alone = beams;
        for (const size_t member : groups[k]) {
            alone[member].target = true;
        }
        const double noise =
          std::hypot(this->rangeNoiseStd, this->rangeNoiseRatio * alone[groups[k][0]].range);
        const ShapeFit fit(this->shape, alone, this->columns, noise);
        const ShapePose searched = fit.search();
        // From afar other attitudes fit about as well as the one it is meant to hold.
        const ShapePose meant = fit.from(meant_ST);
        const ShapePose& tried = meant.quality > searched.quality - ALIKE ? meant : searched;
        if (tried.quality > best.quality) {
            best = tried;
            hits = static_cast<int>(groups[k].size());
        }
    }
    return best;
}

void LidarTracker::take(const LidarScanMsgPayload& scan, const NavAttMsgPayload& attitude,
                        double now)
{
    // The carrier's attitude when the beams left.
    const Eigen::Vector3d rate_B = vector(attitude.omega_BN_B);
    const Eigen::Matrix3d dcm_NB = cArray2EigenMRPd(attitude.sigma_BN).toRotationMatrix() *
                                   turned(rate_B * (scan.scanTime - attitude.timeTag));
    const Eigen::Matrix3d dcm_NS = dcm_NB * Eigen::MRPd(this->sigma_SB).toRotationMatrix();
    const Eigen::Vector3d r_SB_N = dcm_NB * this->r_SB_B;
    const double late = now - scan.scanTime;

    const std::vector<Beam> beams = this->read(scan);
    this->columns = 1;
    while (this->columns < beams.size() &&
           scan.elevation[this->columns] == scan.elevation[this->columns - 1]) {
        this->columns++;
    }
    if (beams.size() % this->columns != 0) {
        this->columns = 0;
    }
    ShapePose pose;
    int hits = 0;
    bool elsewhere = false; // the shape fits only away from the estimate
    if (this->tracking) {
        this->followed++;
        const Eigen::Vector3d r_TB_N = this->state.head<3>() - late * this->state.tail<3>();
        pose = this->follow(beams, dcm_NS.transpose() * (r_TB_N - r_SB_N), dcm_NS, scan.scanTime,
                            hits);
        if (pose.quality < this->keepQuality) {
            int found = 0;
            const ShapePose other =
              this->find(beams, dcm_NS.transpose() * this->meant_NT, found);
            if (other.quality >= this->findQuality) {
                pose = other;
                hits = found;
                elsewhere = true;
            }
        }
    } else {
        pose = this->find(beams, dcm_NS.transpose() * this->meant_NT, hits);
    }
    this->quality = pose.quality;
    this->lastHits = hits;
    if (pose.quality < (this->tracking ? this->keepQuality : this->findQuality)) {
        return;
    }

    const Eigen::Vector3d place = r_SB_N + dcm_NS * pose.center;
    const Eigen::Vector3d line = (dcm_NS * pose.center).normalized();
    const double swing = this->attitudeNoise * pose.center.norm();
    const Eigen::Matrix3d noise =
      dcm_NS * pose.covariance * dcm_NS.transpose() +
      swing * swing * (Eigen::Matrix3d::Identity() - line * line.transpose());
    const Eigen::Matrix3d dcm_NT_new = dcm_NS * pose.dcm_ST;

    if (this->tracking) {
        Eigen::Matrix<double, 3, 6> seen;
        seen << Eigen::Matrix3d::Identity(), -late * Eigen::Matrix3d::Identity();
        const Eigen::Vector3d off = place - seen * this->state;
        const Eigen::Matrix3d total = seen * this->covariance * seen.transpose() + noise;
        const Eigen::LDLT<Eigen::Matrix3d> solver(total);
        const Eigen::Matrix3d allowed =
          total + std::pow(this->shapeError, 2) * Eigen::Matrix3d::Identity();
        if (elsewhere || off.dot(allowed.ldlt().solve(off)) > REFUSE_PAST) {
            if (++this->refused < REFUSED_MOST) {
                return;
            }
            this->forget();
        } else {
            const Eigen::Matrix<double, 6, 3> gain =
              solver.solve(seen * this->covariance).transpose();
            this->state += gain * off;
            // Joseph's form keeps the covariance symmetric and positive.
            const Matrix6d kept = Matrix6d::Identity() - gain * seen;
            this->covariance =
              kept * this->covariance * kept.transpose() + gain * noise * gain.transpose();
            const double since = scan.scanTime - this->attitudeTime;
            const Eigen::AngleAxisd turn(dcm_NT_new * this->dcm_NT.transpose());
            // A larger turn is another attitude that looks alike, not motion.
            this->spin_N = turn.angle() < 0.7 && since > 0.0
                             ? Eigen::Vector3d(turn.axis() * turn.angle() / since)
                             : Eigen::Vector3d(Eigen::Vector3d::Zero());
        }
    }
    if (!this->tracking) {
        this->tracking = true;
        this->state << place, Eigen::Vector3d::Zero();
        this->covariance.topLeftCorner<3, 3>() = noise;
        this->covariance.bottomRightCorner<3, 3>() =
          FIRST_SPEED * FIRST_SPEED * Eigen::Matrix3d::Identity();
        // The place is the scan's; since then it moved at a speed not yet known.
        Matrix6d since = Matrix6d::Identity();
        since.topRightCorner<3, 3>() = late * Eigen::Matrix3d::Identity();
        this->covariance = since * this->covariance * since.transpose();
        this->quality = pose.quality;
        this->lastHits = hits;
    }
    this->refused = 0;
    this->turn(pose, dcm_NS, late, scan.scanTime);
    this->dcm_NT = dcm_NT_new;
    this->attitudeTime = this->measuredTime = scan.scanTime;
}

/*! Take the attitude of a fitted pose into the attitude filter. */
void LidarTracker::turn(const ShapePose& pose, const Eigen::Matrix3d& dcm_NS, double late,
                        double measured)
{
    const Eigen::Matrix3d noise =
      dcm_NS * pose.turnCovariance * dcm_NS.transpose() +
      std::pow(this->attitudeNoise, 2) * Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d expected =
      this->turning ? turned(-late * this->rate_N) * this->held_NT : this->meant_NT;
    Eigen::Vector3d off = Eigen::Vector3d::Constant(2.0 * M_PI);
    Eigen::Matrix3d nearest = expected;
    for (const auto& other : this->alike) {
        const Eigen::Matrix3d seen = dcm_NS * pose.dcm_ST * other;
        const Eigen::AngleAxisd by(Eigen::Matrix3d(seen * expected.transpose()));
        if (by.angle() < off.norm()) {
            off = by.angle() * by.axis();
            nearest = seen;
        }
    }
    if (this->turning) {
        Eigen::Matrix<double, 3, 6> seen;
        seen << Eigen::Matrix3d::Identity(), -late * Eigen::Matrix3d::Identity();
        const Eigen::Matrix3d total = seen * this->turnCovariance * seen.transpose() + noise;
        const double fixed = std::pow(this->shapeError / this->shape.radius(), 2);
        const Eigen::Matrix3d allowed = total + fixed * Eigen::Matrix3d::Identity();
        if (off.dot(allowed.ldlt().solve(off)) > REFUSE_PAST) {
            if (++this->turnRefused < REFUSED_MOST) {
                return;
            }
            this->turning = false;
        } else {
            const Eigen::Matrix<double, 6, 3> gain =
              total.ldlt().solve(seen * this->turnCovariance).transpose();
            const Vector6d change = gain * off;
            this->held_NT = turned(change.head<3>()) * this->held_NT;
            this->rate_N += change.tail<3>();
            const Matrix6d kept = Matrix6d::Identity() - gain * seen;
            this->turnCovariance =
              kept * this->turnCovariance * kept.transpose() + gain * noise * gain.transpose();
        }
    }
    if (!this->turning) {
        this->turning = true;
        this->held_NT = nearest;
        this->rate_N.setZero();
        Matrix6d since = Matrix6d::Identity();
        since.topRightCorner<3, 3>() = late * Eigen::Matrix3d::Identity();
        this->turnCovariance.setZero();
        this->turnCovariance.topLeftCorner<3, 3>() = noise;
        this->turnCovariance.bottomRightCorner<3, 3>() =
          FIRST_SPIN * FIRST_SPIN * Eigen::Matrix3d::Identity();
        this->turnCovariance = since * this->turnCovariance * since.transpose();
    }
    this->turnRefused = 0;
    this->turnedTime = measured;
}

void LidarTracker::write(uint64_t CurrentSimNanos, const NavTransMsgPayload& own)
{
    const double now = static_cast<double>(CurrentSimNanos) * NANO2SEC;
    const double age = this->tracking ? now - this->measuredTime : 0.0;
    const double speed =
      std::sqrt(std::max(0.0, this->covariance.diagonal().tail<3>().maxCoeff()));
    // One refused scan is a poor fit; more mean the target moves otherwise than estimated.
    const bool usable = this->tracking && this->refused < 2 && age <= this->maxCoast &&
                        speed <= this->settledSpeed;

    TargetTrackMsgPayload track = this->trackOutMsg.zeroMsgPayload;
    track.timeTag = now;
    track.valid = this->tracking;
    track.usable = usable;
    eigenVector3d2CArray(this->state.head<3>(), track.r_TB_N);
    eigenVector3d2CArray(this->state.tail<3>(), track.v_TB_N);
    for (int row = 0; row < 6; row++) {
        for (int column = 0; column < 6; column++) {
            // The shape's error is the same in every scan, so no number of them averages it out.
            const double fixed =
              this->tracking && row == column && row < 3 ? std::pow(this->shapeError, 2) : 0.0;
            track.covariance[6 * row + column] = this->covariance(row, column) + fixed;
        }
    }
    const auto worst = [](const Eigen::Matrix3d& of) {
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> axes(of, Eigen::EigenvaluesOnly);
        return axes.eigenvalues()[2];
    };
    if (this->turning) {
        const double fixed = std::pow(this->shapeError / this->shape.radius(), 2);
        track.angleSigma = std::sqrt(worst(this->turnCovariance.topLeftCorner<3, 3>()) + fixed);
        track.rateSigma = std::sqrt(worst(this->turnCovariance.bottomRightCorner<3, 3>()));
    }
    track.sinceMeasurement = age;
    track.fitQuality = this->quality;
    track.hits = this->lastHits;
    this->trackOutMsg.write(&track, this->moduleID, CurrentSimNanos);

    HillRelStateMsgPayload relative = this->relOutMsg.zeroMsgPayload;
    if (this->tracking) {
        const Eigen::Vector3d r = vector(own.r_BN_N) + this->state.head<3>();
        const Eigen::Vector3d v = vector(own.v_BN_N) + this->state.tail<3>();
        const Eigen::Vector3d momentum = r.cross(v);
        if (momentum.norm() > 0.0) {
            Eigen::Matrix3d dcm_HN;
            dcm_HN.row(0) = r.normalized();
            dcm_HN.row(2) = momentum.normalized();
            dcm_HN.row(1) = dcm_HN.row(2).cross(dcm_HN.row(0));
            const Eigen::Vector3d turning(0.0, 0.0, momentum.norm() / r.squaredNorm());
            const Eigen::Vector3d place = -(dcm_HN * this->state.head<3>());
            const Eigen::Vector3d motion =
              -(dcm_HN * this->state.tail<3>()) - turning.cross(place);
            eigenVector3d2CArray(place, relative.r_DC_H);
            eigenVector3d2CArray(motion, relative.v_DC_H);
        }
    }
    this->relOutMsg.write(&relative, this->moduleID, CurrentSimNanos);

    DeviceStatusMsgPayload status = this->statusOutMsg.zeroMsgPayload;
    status.deviceStatus = usable ? On : Off;
    this->statusOutMsg.write(&status, this->moduleID, CurrentSimNanos);

    NavAttMsgPayload pointing = this->attOutMsg.zeroMsgPayload;
    if (this->turning) {
        pointing.timeTag = now;
        eigenMRPd2CArray(eigenC2MRP(this->held_NT.transpose()), pointing.sigma_BN);
        eigenVector3d2CArray(this->held_NT.transpose() * this->rate_N, pointing.omega_BN_B);
    }
    this->attOutMsg.write(&pointing, this->moduleID, CurrentSimNanos);
    status.deviceStatus = this->turning && this->turnRefused < 2 &&
                              now - this->turnedTime <= this->maxCoast &&
                              track.angleSigma <= this->settledAngle &&
                              track.rateSigma <= this->settledSpin
                            ? On
                            : Off;
    this->attStatusOutMsg.write(&status, this->moduleID, CurrentSimNanos);
}
