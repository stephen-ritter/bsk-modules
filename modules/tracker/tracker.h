#ifndef BSK_LIDAR_TRACKER_H
#define BSK_LIDAR_TRACKER_H

#include <Eigen/Dense>
#include <cstdint>
#include <vector>

#include "architecture/_GeneralModuleFiles/sys_model.h"
#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/DeviceStatusMsgPayload.h"
#include "architecture/msgPayloadDefC/HillRelStateMsgPayload.h"
#include "architecture/msgPayloadDefC/NavAttMsgPayload.h"
#include "architecture/msgPayloadDefC/NavTransMsgPayload.h"
#include "architecture/utilities/bskLogging.h"

#include "LidarScanMsgPayload.h"
#include "TargetTrackMsgPayload.h"
#include "shapeFit.h"
#include "targetShape.h"

/*! @brief Finds a vehicle of known shape in a lidar's scans and follows it.
 *
 *  It reads what a flight computer has: the scan, and the carrier's own navigation. Each scan
 *  is split into separate objects; the one the shape fits is the target. A Kalman filter turns
 *  the fitted centers into position and velocity, with gravity's difference between the two
 *  vehicles and the carrier's own accumulated velocity change between scans.
 *
 *  A second filter does the same for the target's attitude and body rate. A shape that looks
 *  the same after a half turn leaves more than one attitude: the first is the one nearest
 *  ``sigma_TH``, where the target is meant to point, and each later one the nearest to the last.
 */
class LidarTracker : public SysModel
{
public:
    LidarTracker();
    ~LidarTracker() override = default;

    void Reset(uint64_t CurrentSimNanos) override;
    void UpdateState(uint64_t CurrentSimNanos) override;

    Eigen::MatrixXd boxes;     //!< [m] the target's shape in its body frame, a box to a row:
                               //!< x, y, z of its center, then its size along x, y, z
    Eigen::Vector3d r_SB_B;    //!< [m] the lidar in the carrier's body frame
    Eigen::Vector3d sigma_SB;  //!< [-] the lidar frame's attitude in the carrier's body frame
    double mu;                 //!< [m^3/s^2] gravity of the body both vehicles orbit
    double rangeNoiseStd;      //!< [m] the lidar's range noise at any distance
    double rangeNoiseRatio;    //!< [-] the lidar's range noise per distance
    double shapeError;         //!< [m] how far the boxes may lie from the real surface
    double attitudeNoise;      //!< [rad] error of the carrier's own attitude
    double accelNoise;         //!< [m/s^2] unmodelled acceleration, steady over a second;
                               //!< as much as the target's thrust gives, if it may thrust
    double thrustNoise;        //!< [-] share of the carrier's velocity change not trusted
    double objectGap;          //!< [m] empty space that separates two objects
    int minHits;               //!< [-] fewest returns to fit the shape to
    double findQuality;        //!< [-] fit quality that starts a track
    double keepQuality;        //!< [-] fit quality that a track's scans need
    Eigen::Vector3d sigma_TH;  //!< [-] attitude the target is meant to hold in its Hill frame
    double spinNoise;          //!< [rad/s^2] unmodelled change of its rate, steady over a second
    double settledAngle;       //!< [rad] attitude uncertainty under which it is usable
    double settledSpin;        //!< [rad/s] rate uncertainty under which it is usable
    double maxCoast;           //!< [s] age at which an estimate is no longer usable
    double dropAfter;          //!< [s] age at which an estimate is forgotten
    double settledSpeed;       //!< [m/s] velocity uncertainty under which it is usable

    ReadFunctor<LidarScanMsgPayload> scanInMsg;  //!< the lidar's report
    ReadFunctor<NavAttMsgPayload> attInMsg;      //!< the carrier's attitude estimate
    ReadFunctor<NavTransMsgPayload> transInMsg;  //!< the carrier's position estimate

    Message<TargetTrackMsgPayload> trackOutMsg;  //!< the estimate, inertial axes
    Message<HillRelStateMsgPayload> relOutMsg;   //!< carrier about target, target's Hill frame
    Message<DeviceStatusMsgPayload> statusOutMsg; //!< on while the estimate is usable
    Message<NavAttMsgPayload> attOutMsg;         //!< the target's attitude and body rate
    Message<DeviceStatusMsgPayload> attStatusOutMsg; //!< on while those are usable

    BSKLogger bskLogger; //!< Basilisk's logger

private:
    using Vector6d = Eigen::Matrix<double, 6, 1>;
    using Matrix6d = Eigen::Matrix<double, 6, 6>;

    void forget();
    void carry(double seconds, const Eigen::Vector3d& gained_N, const Eigen::Vector3d& r_BN_N);
    void take(const LidarScanMsgPayload& scan, const NavAttMsgPayload& attitude, double now);
    std::vector<Beam> read(const LidarScanMsgPayload& scan) const;
    std::vector<std::vector<size_t>> objects(const std::vector<Beam>& beams) const;
    ShapePose follow(const std::vector<Beam>& beams, const Eigen::Vector3d& expected_S,
                     const Eigen::Matrix3d& dcm_NS, double scanTime, int& hits) const;
    ShapePose hold(const std::vector<Beam>& beams, const Eigen::Vector3d& expected_S,
                   const Eigen::Matrix3d& dcm_NS, double scanTime) const;
    ShapePose find(const std::vector<Beam>& beams, const Eigen::Matrix3d& meant_ST,
                   int& hits) const;
    void turn(const ShapePose& pose, const Eigen::Matrix3d& dcm_NS, double late,
              double measured);
    void write(uint64_t CurrentSimNanos, const NavTransMsgPayload& own);

    TargetShape shape;
    bool tracking = false;
    Vector6d state = Vector6d::Zero();
    Matrix6d covariance = Matrix6d::Zero();
    Eigen::Matrix3d dcm_NT = Eigen::Matrix3d::Identity();
    Eigen::Vector3d spin_N = Eigen::Vector3d::Zero();
    double attitudeTime = 0.0;
    std::vector<Eigen::Matrix3d> alike;                        //!< the shape's look-alikes
    Eigen::Matrix3d meant_NT = Eigen::Matrix3d::Identity();    //!< where it is meant to point
    bool turning = false;                                      //!< whether an attitude is held
    Eigen::Matrix3d held_NT = Eigen::Matrix3d::Identity();
    Eigen::Vector3d rate_N = Eigen::Vector3d::Zero();
    Matrix6d turnCovariance = Matrix6d::Zero();                //!< of a small turn, then the rate
    double turnedTime = 0.0;
    int turnRefused = 0;
    int followed = 0; //!< scans since the target was found
    double measuredTime = 0.0;
    double quality = 0.0;
    size_t columns = 0; //!< beams to a row of the last scan, 0 for no grid
    int lastHits = 0;
    int refused = 0;
    double lastScan = -1.0;
    uint64_t lastNanos = 0;
    Eigen::Vector3d lastGain_B = Eigen::Vector3d::Zero();
};

#endif
