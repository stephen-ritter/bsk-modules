#ifndef TARGET_TRACK_MESSAGE_H
#define TARGET_TRACK_MESSAGE_H

/*! Where a tracker holds its target to be, from the carrier's body point to the target's. */
typedef struct
{
    double timeTag;          //!< [s] time of the estimate
    int valid;               //!< [-] 1 while there is an estimate, settled or not
    int usable;              //!< [-] 1 while the estimate is settled and recent
    double r_TB_N[3];        //!< [m] target relative to carrier, inertial axes
    double v_TB_N[3];        //!< [m/s] its inertial rate of change
    double covariance[36];   //!< [m, m/s] covariance of position and velocity, row by row
    double angleSigma;       //!< [rad] uncertainty of the target's attitude about its worst axis
    double rateSigma;        //!< [rad/s] uncertainty of its body rate about its worst axis
    double sinceMeasurement; //!< [s] age of the last scan the estimate took
    double fitQuality;       //!< [-] share of the last scan's beams the fitted shape explains
    int hits;                //!< [-] beams of the last scan taken for the target
} TargetTrackMsgPayload;

#endif
