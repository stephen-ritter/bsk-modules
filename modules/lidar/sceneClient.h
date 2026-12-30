#ifndef BSK_LIDAR_SCENE_CLIENT_H
#define BSK_LIDAR_SCENE_CLIENT_H

#include <array>
#include <string>
#include <vector>

/*! Where one spacecraft is, inertial. */
struct ScenePose
{
    std::string name;               //!< its name in the scene
    std::array<double, 3> position; //!< [m] r_BN_N
    std::array<double, 3> sigma;    //!< [-] sigma_BN
};

/*! What each ray met, in the order they were asked. */
struct SceneScan
{
    std::vector<double> range;      //!< [m] 0 for a ray that met nothing
    std::vector<float> incidence;   //!< [-] cosine between ray and surface normal
    std::vector<float> reflectance; //!< [-] diffuse reflectance
    std::vector<int> craft;         //!< [-] index into names; -1 for none
    std::vector<std::string> names; //!< the scene's spacecraft
};

/*! Asks a scryer renderer where rays meet its scene (its ``SCAN`` request). */
class SceneClient
{
public:
    SceneClient() = default;
    ~SceneClient();
    SceneClient(const SceneClient&) = delete;
    SceneClient& operator=(const SceneClient&) = delete;

    /*! Connect to the renderer at a ZeroMQ endpoint, dropping any earlier connection. */
    void connect(const std::string& endpoint, int timeoutMs);
    void close();

    /*! Cast rays; throws std::runtime_error with the reason when there is no answer.
     *  @param directions inertial unit vectors, three values per ray */
    SceneScan scan(const std::string& carrier,
                   const std::vector<ScenePose>& poses,
                   const std::array<double, 3>& origin,
                   const std::vector<double>& directions,
                   double maxRange);

private:
    void* context = nullptr;
    void* socket = nullptr;
    std::string endpoint;
};

#endif
