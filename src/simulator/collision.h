#ifndef __COLLISION_H__
#define __COLLISION_H__

#include <unordered_map>
#include <unordered_set>

#include "../common/common.h"
#include "../common/transform.hpp"
#include "../render/mesh.h"
#include "spatial_hash.hpp"
#include "voxel_grid.hpp"

// collision class
class Collision {
    REFLECT_FRIEND
private:
    struct CollisionPlane {
        vec3 normal;
        vec3 point;
        bool isGround;

        CollisionPlane(const vec3& n, const vec3& p) : normal(n.normalized()), point(p) {}
    };
    // soft body collision data cache
    struct SoftBodyCache {
        std::unique_ptr<SpatialHash> spatialHash;
        std::vector<vec3> lastPositions;
        std::vector<int> componentIDs;
        bool needsRebuild = true;
    };

    float boundsSize = 5.0f;
    float collisionResponse = 0.8f;
    float collisionRadius = 0.1f;

    // friction parameters
    float staticFrictionCoefficient = 0.5f;
    float dynamicFrictionCoefficient = 0.3f;
    float groundFrictionStrength = 0.8f;
    bool enableGroundFriction = true;


    const float POSITION_TOLERANCE = 1e-6f;
    const float VELOCITY_TOLERANCE = 1e-4f;
    const float GROUND_Y_THRESHOLD = 0.01f;


    // collision planes
    std::vector<CollisionPlane> collisionPlanes;

    // soft body registration
    std::vector<TetMesh*> softBodies;

    // soft body caches for all mesh
    std::unordered_map<TetMesh*, SoftBodyCache> softBodyCaches;

    // initialize collision planes
    void InitializeCollisionPlanes();

    // resolve wall collisions
    void ResolveWallCollisions(TetMesh& softBody,
        const Eigen::Matrix4f& worldMatrix,
        float timeStep);

    // apply friction
    void ApplyFriction(vec3& velocity, const vec3& groundNormal,
        float invMass, float timeStep);

    // build acceleration structures
    void BuildAccelerationStructures(TetMesh& body, const Eigen::Matrix4f& worldMatrix);

    // incremental update acceleration structures
    void UpdateAccelerationStructuresIncremental(TetMesh& body, const Eigen::Matrix4f& worldMatrix);

    // calculate connected components to determine the independent blocks after cutting
    void UpdateConnectedComponents(TetMesh& body, SoftBodyCache& cache);

    // point transformation helper functions
    static vec3 TransformPoint(const Eigen::Matrix4f& matrix, const vec3& point);
    static vec3 InverseTransformPoint(const Eigen::Matrix4f& matrix, const vec3& point);

public:
    Collision();

    // set parameters
    void SetBoundsSize(float size) { boundsSize = size; InitializeCollisionPlanes(); }
    void SetCollisionResponse(float response) { collisionResponse = response; }
    void SetCollisionRadius(float radius) { collisionRadius = radius; }
    void SetFrictionParameters(
        float staticFric, float dynamicFric,
        float groundStrength, bool enable) {
        staticFrictionCoefficient = staticFric;
        dynamicFrictionCoefficient = dynamicFric;
        groundFrictionStrength = groundStrength;
        enableGroundFriction = enable;
    }

    // register/unregister soft body
    void RegisterSoftBody(TetMesh* softBody);
    void UnregisterSoftBody(TetMesh* softBody);

    // resolve collisions
    void ResolveCollisions(TetMesh& softBody,
        const Eigen::Matrix4f& worldMatrix,
        float timeStep);

    // update acceleration structures
    void UpdateAccelerationStructures(TetMesh& softBody, const Eigen::Matrix4f& worldMatrix);

    // force rebuild acceleration structures
    void RebuildAccelerationStructures(TetMesh& softBody, const Eigen::Matrix4f& worldMatrix);

    // call after cutting
    void ResetCollisionTopology(TetMesh* softBody, const Eigen::Matrix4f& worldMatrix) {
        auto it = softBodyCaches.find(softBody);
        if (it != softBodyCaches.end()) {
            // reset the smart pointers to free old acceleration structures
            it->second.spatialHash.reset();

            // clear cached positions (this is crucial to prevent out-of-bounds on next frame)
            it->second.lastPositions.clear();

            // force a rebuild immediately to sync with the new mesh size
            BuildAccelerationStructures(*softBody, worldMatrix);

            // mark as clean so it doesn't try to rebuild again unnecessarily
            it->second.needsRebuild = false;
        }
    }

};
//deformation.setCollisionParameters(
//    5.0f,    // boundary size
//    0.8f,    // restitution coefficient
//    0.1f,    // collision radius
//    true,    // enable friction
//    0.5f,    // static friction coefficient
//    0.3f,    // dynamic friction coefficient
//    0.8f     // ground friction strength
//);

REFLECT_BEGIN(Collision)
    REFLECT_FIELD(boundsSize)
    REFLECT_FIELD(collisionResponse)
    REFLECT_FIELD(collisionRadius)
    REFLECT_FIELD(staticFrictionCoefficient)
    REFLECT_FIELD(dynamicFrictionCoefficient)
    REFLECT_FIELD(groundFrictionStrength)
    REFLECT_FIELD(enableGroundFriction)
REFLECT_END()

#endif