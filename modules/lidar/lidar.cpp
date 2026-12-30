#include "lidar.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include "architecture/utilities/avsEigenSupport.h"
#include "architecture/utilities/macroDefinitions.h"

Lidar::Lidar()
  : endpoint("tcp://localhost:5556"),
    timeout(30.0),
    r_SB_B(Eigen::Vector3d::Zero()),
    sigma_SB(Eigen::Vector3d::Zero()),
    columns(64),
    rows(64),
    azimuthSpan(0.35),
    elevationSpan(0.35),
    scanPeriod(1.0),
    whiteRange(2000.0),
    minRange(0.1),
    rangeNoiseStd(0.0),
    rangeNoiseRatio(0.0),
    rangeBias(0.0),
    intensityNoise(0.0),
    powerDraw(0.0),
    lost(false)
{
}

void Lidar::addVehicle(const std::string& name, Message<SCStatesMsgPayload>* stateMsg)
{
    if (std::find(this->names.begin(), this->names.end(), name) != this->names.end()) {
        this->bskLogger.bskError("Lidar: vehicle %s is added twice", name.c_str());
    }
    this->names.push_back(name);
    this->stateInMsgs.push_back(stateMsg->addSubscriber());
}

void Lidar::Reset(uint64_t CurrentSimNanos)
{
    if (std::find(this->names.begin(), this->names.end(), this->carrier) == this->names.end()) {
        this->bskLogger.bskError("Lidar: carrier '%s' is not among the vehicles added",
                                 this->carrier.c_str());
    }
    if (this->columns == 0 || this->rows == 0 || this->scanPeriod <= 0.0 ||
        this->whiteRange <= 0.0) {
        this->bskLogger.bskError(
          "Lidar: columns, rows, scanPeriod and whiteRange must be more than zero");
    }
    this->azimuth.clear();
    this->elevation.clear();
    this->beams_S.clear();
    const auto step = [](uint32_t k, uint32_t count, double span) {
        return count > 1 ? span * (static_cast<double>(k) / (count - 1) - 0.5) : 0.0;
    };
    for (uint32_t row = 0; row < this->rows; row++) {
        const double up = step(row, this->rows, this->elevationSpan);
        for (uint32_t column = 0; column < this->columns; column++) {
            const double across = step(column, this->columns, this->azimuthSpan);
            this->azimuth.push_back(across);
            this->elevation.push_back(up);
            this->beams_S.emplace_back(std::cos(up) * std::cos(across),
                                       std::cos(up) * std::sin(across),
                                       std::sin(up));
        }
    }
    this->generator.seed(this->RNGSeed);
    // vizInterface gives the renderer no scene at time zero.
    this->nextScan = CurrentSimNanos + this->periodNanos();
    try {
        this->scene.connect(this->endpoint, static_cast<int>(this->timeout * 1000.0));
    } catch (const std::runtime_error& why) {
        this->bskLogger.bskError("Lidar: %s", why.what());
    }
}

uint64_t Lidar::periodNanos() const
{
    return static_cast<uint64_t>(std::llround(this->scanPeriod * SEC2NANO));
}

/*! A standard normal draw. The library's distribution differs between libraries. */
double Lidar::normal()
{
    const double unit = 1.0 / 18446744073709551616.0;
    const double a = (static_cast<double>(this->generator()) + 0.5) * unit;
    const double b = (static_cast<double>(this->generator()) + 0.5) * unit;
    return std::sqrt(-2.0 * std::log(a)) * std::cos(2.0 * M_PI * b);
}

/*! A load is negative in a power node's report. */
void Lidar::evaluatePowerModel(PowerNodeUsageMsgPayload* usage)
{
    usage->netPower = -this->powerDraw;
}

void Lidar::UpdateState(uint64_t CurrentSimNanos)
{
    PowerNodeBase::UpdateState(CurrentSimNanos);
    if (this->powerStatus <= 0) {
        // Turned on, it takes its first scan a period later.
        this->nextScan = CurrentSimNanos + this->periodNanos();
        return;
    }
    if (CurrentSimNanos < this->nextScan) {
        return;
    }
    this->nextScan += this->periodNanos();

    std::vector<ScenePose> poses;
    Eigen::Vector3d origin_N;
    Eigen::Matrix3d dcm_NS;
    for (size_t k = 0; k < this->names.size(); k++) {
        SCStatesMsgPayload state = this->stateInMsgs[k]();
        poses.push_back({this->names[k],
                         {state.r_BN_N[0], state.r_BN_N[1], state.r_BN_N[2]},
                         {state.sigma_BN[0], state.sigma_BN[1], state.sigma_BN[2]}});
        if (this->names[k] == this->carrier) {
            Eigen::MRPd sigma_BN = cArray2EigenMRPd(state.sigma_BN);
            Eigen::MRPd attitude_SB(this->sigma_SB);
            const Eigen::Matrix3d dcm_NB = sigma_BN.toRotationMatrix();
            origin_N = cArray2EigenVector3d(state.r_BN_N) + dcm_NB * this->r_SB_B;
            dcm_NS = dcm_NB * attitude_SB.toRotationMatrix();
        }
    }
    std::vector<double> directions;
    directions.reserve(3 * this->beams_S.size());
    for (const auto& beam_S : this->beams_S) {
        const Eigen::Vector3d beam_N = dcm_NS * beam_S;
        directions.insert(directions.end(), {beam_N[0], beam_N[1], beam_N[2]});
    }

    SceneScan met;
    const auto asked = std::chrono::steady_clock::now();
    try {
        met = this->scene.scan(this->carrier,
                               poses,
                               {origin_N[0], origin_N[1], origin_N[2]},
                               directions,
                               this->whiteRange);
    } catch (const std::runtime_error& why) {
        this->bskLogger.bskError("Lidar: %s", why.what());
        return;
    }
    const std::chrono::duration<double> took = std::chrono::steady_clock::now() - asked;

    std::vector<int> vehicle(met.names.size(), -1);
    for (size_t k = 0; k < met.names.size(); k++) {
        const auto found = std::find(this->names.begin(), this->names.end(), met.names[k]);
        if (found != this->names.end()) {
            vehicle[k] = static_cast<int>(found - this->names.begin());
        }
    }

    const double now = static_cast<double>(CurrentSimNanos) * NANO2SEC;
    LidarScanMsgPayload scan = this->scanOutMsg.zeroMsgPayload;
    LidarTruthMsgPayload truth = this->truthOutMsg.zeroMsgPayload;
    scan.scanTime = truth.scanTime = now;
    scan.azimuth = this->azimuth;
    scan.elevation = this->elevation;
    truth.answerTime = took.count();
    for (size_t k = 0; k < met.range.size(); k++) {
        // Drawn for every beam, so one beam's return does not change another's noise.
        const double strengthDraw = this->normal();
        const double rangeDraw = this->normal();
        const double distance = met.range[k];
        double strength = 0.0;
        if (distance >= this->minRange && !this->lost) {
            const double far = this->whiteRange / distance;
            strength = met.reflectance[k] * met.incidence[k] * far * far *
                       (1.0 + this->intensityNoise * strengthDraw);
        }
        const bool detected = strength >= 1.0;
        const double noise = std::hypot(this->rangeNoiseStd, this->rangeNoiseRatio * distance);
        scan.range.push_back(detected ? std::max(distance + this->rangeBias + noise * rangeDraw, 0.0)
                                      : 0.0);
        scan.intensity.push_back(detected ? strength : 0.0);
        truth.range.push_back(distance);
        truth.incidence.push_back(met.incidence[k]);
        truth.vehicle.push_back(met.craft[k] < 0 ? -1 : vehicle[met.craft[k]]);
    }
    this->scanOutMsg.write(&scan, this->moduleID, CurrentSimNanos);
    this->truthOutMsg.write(&truth, this->moduleID, CurrentSimNanos);
}
