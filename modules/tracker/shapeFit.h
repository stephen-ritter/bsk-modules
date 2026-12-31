#ifndef BSK_SHAPE_FIT_H
#define BSK_SHAPE_FIT_H

#include <Eigen/Dense>
#include <utility>
#include <vector>

#include "targetShape.h"

/*! One beam of a scan, from the sensor. */
struct Beam
{
    Eigen::Vector3d direction;
    double range;    //!< [m] 0 without a return
    bool target;     //!< whether its return is taken for the target
};

/*! The target's place and attitude in the sensor frame. */
struct ShapePose
{
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    Eigen::Matrix3d dcm_ST = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero(); //!< [m^2] of the center
    Eigen::Matrix3d turnCovariance = Eigen::Matrix3d::Zero(); //!< [rad^2] of the attitude
    double quality = 0.0; //!< share of the beams at or on the target the pose explains
};

/*! @brief Lays a known shape on the beams of one scan.
 *
 *  Returns pull the surface onto themselves and beams that passed by push it out of their
 *  way. The outline is laid midway between neighbours of which one met the target and one
 *  did not, which holds a face that is seen square on.
 */
class ShapeFit
{
public:
    /*! ``columns`` is how many beams make a row of the scan, 0 for beams in no grid. */
    ShapeFit(const TargetShape& shape,
             const std::vector<Beam>& scan,
             size_t columns,
             double rangeNoise);

    /*! Improve a pose that is within about a quarter turn of the truth. */
    ShapePose refine(const ShapePose& start) const;

    /*! Improve a pose further, past an attitude a few degrees off that fits nearly as well. */
    ShapePose settle(const ShapePose& pose) const;

    /*! Find the pose from an attitude alone. */
    ShapePose from(const Eigen::Matrix3d& dcm_ST) const;

    /*! Find the pose with no attitude to start from. */
    ShapePose search() const;

    int hits() const { return static_cast<int>(this->returns.size()); }

private:
    double explained(const ShapePose& pose, size_t most) const;
    bool edge(const ShapePose& pose, const Eigen::Vector3d& inside,
              const Eigen::Vector3d& outside, double& off, Eigen::Vector3d& gradient_T,
              Eigen::Vector3d& point_S) const;
    Eigen::Vector3d placed(const Eigen::Matrix3d& dcm_ST) const;

    const TargetShape& shape;
    std::vector<Beam> beams;
    std::vector<size_t> returns; //!< beams with a return from the target
    std::vector<size_t> passes;  //!< beams that went by near it
    //! Neighbouring beams with the target's outline between them, the one that met it first.
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> edges;
    Eigen::Vector3d middle = Eigen::Vector3d::Zero(); //!< [m] mean of the target's returns
    double noise;
    double spacing = 0.0; //!< [rad] between neighbouring beams
};

#endif
