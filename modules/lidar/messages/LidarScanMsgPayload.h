#ifndef LIDAR_SCAN_MESSAGE_H
#define LIDAR_SCAN_MESSAGE_H

#include <vector>

/*! What a lidar reports of one scan: beams in firing order, and nothing the
 *  instrument could not know. */
typedef struct
{
    double scanTime;                //!< [s] when the beams left
    std::vector<double> azimuth;    //!< [rad] beam angle about the sensor's z axis from its x axis
    std::vector<double> elevation;  //!< [rad] beam angle toward the sensor's z axis
    std::vector<double> range;      //!< [m] measured distance; 0 for a beam without a return
    std::vector<double> intensity;  //!< [-] strength of the return; 1 is the weakest detected
} LidarScanMsgPayload;

#endif
