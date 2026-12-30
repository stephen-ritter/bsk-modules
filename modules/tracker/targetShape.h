#ifndef BSK_TARGET_SHAPE_H
#define BSK_TARGET_SHAPE_H

#include <Eigen/Dense>
#include <vector>

/*! @brief A vehicle as the boxes it is made of, in its body frame. */
class TargetShape
{
public:
    /*! A signed distance to the surface, negative inside, and the direction it grows in. */
    struct Distance
    {
        double value;
        Eigen::Vector3d gradient;
    };

    /*! Where along a ray it lies deepest inside the shape. */
    struct Passage
    {
        double depth; //!< [m] negative inside; 0 for a ray that passes clear
        double along; //!< [m] where on the ray
    };

    void addBox(const Eigen::Vector3d& center, const Eigen::Vector3d& size);
    bool empty() const { return this->boxes.empty(); }

    /*! Turns of the shape, by right angles about its axes, that leave it looking the same
     *  within ``tolerance`` [m]: each dcm takes the shape onto itself. No turn is the first. */
    std::vector<Eigen::Matrix3d> lookAlikes(double tolerance) const;

    /*! [m] The farthest any corner lies from the body point. */
    double radius() const { return this->reach; }

    Distance distance(const Eigen::Vector3d& point) const;

    /*! [m] The first surface a ray from outside meets, or a negative number for none;
     *  ``normal`` is set to that surface's outward normal. */
    double cast(const Eigen::Vector3d& origin,
                const Eigen::Vector3d& direction,
                Eigen::Vector3d* normal = nullptr) const;

    /*! [m] How close a ray that misses the shape comes to it; ``gradient`` is set to the
     *  direction from the shape to the ray there and ``along`` to where on the ray. */
    double clearance(const Eigen::Vector3d& origin,
                     const Eigen::Vector3d& direction,
                     Eigen::Vector3d& gradient,
                     double& along) const;

    /*! The deepest passage of a ray over its first ``length`` metres. */
    Passage passage(const Eigen::Vector3d& origin,
                    const Eigen::Vector3d& direction,
                    double length) const;

private:
    struct Box
    {
        Eigen::Vector3d center;
        Eigen::Vector3d half;
    };
    static Distance toBox(const Box& box, const Eigen::Vector3d& point);
    /*! Where on a ray, between ``low`` and ``high``, it is least far from or deepest in a box. */
    static double closest(const Box& box,
                          const Eigen::Vector3d& origin,
                          const Eigen::Vector3d& direction,
                          double low,
                          double high);
    static bool crosses(const Box& box,
                        const Eigen::Vector3d& origin,
                        const Eigen::Vector3d& direction,
                        double& enter,
                        double& leave,
                        int& face);

    std::vector<Box> boxes;
    double reach = 0.0;
};

#endif
