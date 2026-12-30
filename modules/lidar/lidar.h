#ifndef BSK_LIDAR_H
#define BSK_LIDAR_H

#include <Eigen/Dense>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/SCStatesMsgPayload.h"
#include "architecture/utilities/bskLogging.h"
#include "simulation/power/_GeneralModuleFiles/powerNodeBase.h"

#include "LidarScanMsgPayload.h"
#include "LidarTruthMsgPayload.h"
#include "sceneClient.h"

/*! @brief A flash lidar on a spacecraft that measures the scene a scryer renderer holds.
 *
 *  Each scan fires a grid of beams at one instant. The renderer says where each first meets a
 *  surface of any vehicle; this module makes of that what the instrument would report.
 *
 *  The sensor frame has x along the boresight, z up the image and y completing it.
 *
 *  A return is as strong as its surface is reflective and square to the beam, and falls with
 *  distance squared. ``whiteRange`` is where a white surface met squarely is just detected.
 *
 *  It is a Basilisk power node. ``nodePowerOutMsg`` reports its draw to a battery, and
 *  ``nodeStatusInMsg`` or ``powerStatus`` turns it off: it then draws nothing and does not scan.
 */
class Lidar : public PowerNodeBase
{
public:
    Lidar();
    ~Lidar() override = default;

    void Reset(uint64_t CurrentSimNanos) override;
    void UpdateState(uint64_t CurrentSimNanos) override;

    /*! Add a vehicle of the scene, by its name there. Every vehicle the scene draws is added,
     *  the one that carries the lidar among them. Where
     *  the vehicles are comes from these messages and what they look like from vizInterface, which
     *  must run earlier in the task. */
    void addVehicle(const std::string& name, Message<SCStatesMsgPayload>* stateMsg);

    std::string carrier;      //!< name of the vehicle that carries the lidar
    std::string endpoint;     //!< ZeroMQ address of the renderer
    double timeout;           //!< [s] wall time the renderer may take to answer
    Eigen::Vector3d r_SB_B;   //!< [m] the sensor in the carrier's body frame
    Eigen::Vector3d sigma_SB; //!< [-] the sensor frame's attitude in the carrier's body frame
    uint32_t columns;         //!< [-] beams across
    uint32_t rows;            //!< [-] beams up
    double azimuthSpan;       //!< [rad] field of view across, first beam to last
    double elevationSpan;     //!< [rad] field of view up, first beam to last
    double scanPeriod;        //!< [s] time between scans, and from reset to the first
    double whiteRange;        //!< [m] farthest detection of a white surface met squarely
    double minRange;          //!< [m] nearest distance measured
    double rangeNoiseStd;     //!< [m] range noise at any distance
    double rangeNoiseRatio;   //!< [-] range noise per distance, combined with rangeNoiseStd
    double rangeBias;         //!< [m] offset of every range
    double intensityNoise;    //!< [-] relative noise of a return's strength
    double powerDraw;         //!< [W] draw while on
    bool lost;                //!< whether the instrument is blind: scans go on without returns

    Message<LidarScanMsgPayload> scanOutMsg;   //!< what the instrument reports
    Message<LidarTruthMsgPayload> truthOutMsg; //!< what the beams truly met

    BSKLogger bskLogger; //!< Basilisk's logger

private:
    void evaluatePowerModel(PowerNodeUsageMsgPayload* usage) override;
    double normal();
    uint64_t periodNanos() const;

    std::vector<std::string> names;
    std::vector<ReadFunctor<SCStatesMsgPayload>> stateInMsgs;
    std::vector<double> azimuth;
    std::vector<double> elevation;
    std::vector<Eigen::Vector3d> beams_S;
    SceneClient scene;
    std::mt19937_64 generator;
    uint64_t nextScan = 0;
};

#endif
