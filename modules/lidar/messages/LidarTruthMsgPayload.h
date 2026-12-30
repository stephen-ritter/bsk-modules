#ifndef LIDAR_TRUTH_MESSAGE_H
#define LIDAR_TRUTH_MESSAGE_H

#include <vector>

/*! What each beam of a scan truly met, for tests and debugging; flight software
 *  does not read this. */
typedef struct
{
    double scanTime;               //!< [s] when the beams left
    std::vector<double> range;     //!< [m] true distance to the first surface; 0 for none
    std::vector<double> incidence; //!< [-] cosine between beam and surface normal
    std::vector<int> vehicle;      //!< [-] vehicle met, in the order they were added; -1 for none
    double answerTime;             //!< [s] wall time the renderer took to answer
} LidarTruthMsgPayload;

#endif
