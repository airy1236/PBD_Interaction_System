#include "collision.h"

#include <queue>

// point transformation helper functions
vec3 Collision::TransformPoint(const Eigen::Matrix4f& matrix, const vec3& point) {
    Eigen::Vector4f homogPoint(point.x(), point.y(), point.z(), 1.0f);
    Eigen::Vector4f transformed = matrix * homogPoint;

    if (std::abs(transformed.w()) > 1e-6f) {
        transformed /= transformed.w();
    }
    return vec3(transformed.x(), transformed.y(), transformed.z());
}

vec3 Collision::InverseTransformPoint(const Eigen::Matrix4f& matrix, const vec3& point) {
    Eigen::Matrix4f inverse = matrix.inverse();
    return TransformPoint(inverse, point);
}

Collision::Collision() {
    InitializeCollisionPlanes();
}

// initialize collision planes
void Collision::InitializeCollisionPlanes() {
    collisionPlanes.clear();

    // ground (y=-boundSize)
    collisionPlanes.emplace_back(vec3(0, 1, 0), vec3(0, -boundsSize, 0));
    // ceiling (y=boundsSize)
    collisionPlanes.emplace_back(vec3(0, -1, 0), vec3(0, boundsSize, 0));
    // left wall (x=-boundsSize)
    collisionPlanes.emplace_back(vec3(1, 0, 0), vec3(-boundsSize, 0, 0));
    // right wall (x=boundsSize)
    collisionPlanes.emplace_back(vec3(-1, 0, 0), vec3(boundsSize, 0, 0));
    // back wall (z=-boundsSize)
    collisionPlanes.emplace_back(vec3(0, 0, 1), vec3(0, 0, -boundsSize));
    // front wall (z=boundsSize)
    collisionPlanes.emplace_back(vec3(0, 0, -1), vec3(0, 0, boundsSize));
}

void Collision::RegisterSoftBody(TetMesh* softBody) {
    if (std::find(softBodies.begin(), softBodies.end(), softBody) == softBodies.end()) {
        softBodies.push_back(softBody);
        softBodyCaches[softBody] = SoftBodyCache();
    }
}

void Collision::UnregisterSoftBody(TetMesh* softBody) {
    auto it = std::find(softBodies.begin(), softBodies.end(), softBody);
    if (it != softBodies.end()) {
        softBodies.erase(it);
        softBodyCaches.erase(softBody);
    }
}

void Collision::ResolveCollisions(TetMesh& softBody,
    const Eigen::Matrix4f& worldMatrix,
    float timeStep) {
    if (softBodies.empty()) return;

    // update acceleration structures
    UpdateAccelerationStructures(softBody, worldMatrix);

    // collision with walls
    ResolveWallCollisions(softBody, worldMatrix, timeStep);

}

void Collision::ResolveWallCollisions(TetMesh& body,
    const Eigen::Matrix4f& worldMatrix,
    float timeStep) {
    #pragma omp parallel for
    for (int i = 0; i < body.prePositions.size(); ++i) {
        // transform to world space
        vec3 worldPos = TransformPoint(worldMatrix, body.prePositions[i]);
        vec3 velocity = body.velocities[i];
        bool isOnGround = false;
        vec3 groundNormal = vec3::Zero();

        // check collision
        for (const auto& plane : collisionPlanes) {
            vec3 diff = worldPos - plane.point;
            float distance = diff.dot(plane.normal);

            if (distance < 0) {
                // check if it is ground collision
                if (std::abs(plane.normal.y() - 1.0f) < 1e-6f &&
                    std::abs(plane.point.y() + boundsSize) < 1e-6f &&
                    std::abs(plane.point.x()) < 1e-6f && std::abs(plane.point.z()) < 1e-6f) {
                    isOnGround = true;
                    groundNormal = plane.normal;
                }

                // move to plane
                worldPos -= plane.normal * distance;

                // adjust velocity (restitution)
                float velocityAlongNormal = velocity.dot(plane.normal);
                if (velocityAlongNormal < 0) {
                    velocity -= plane.normal * velocityAlongNormal * collisionResponse;
                }
            }
        }

        // apply ground friction
        if (enableGroundFriction && isOnGround) {
            ApplyFriction(velocity, groundNormal, body.invMass, timeStep);
        }

        // update positions and velocities
        body.prePositions[i] = InverseTransformPoint(worldMatrix, worldPos);
        body.velocities[i] = velocity;
    }
}

void Collision::ApplyFriction(vec3& velocity, const vec3& groundNormal,
    float invMass, float timeStep) {
    // decompose velocity into normal and tangential components
    float velocityNormal = velocity.dot(groundNormal);
    vec3 velocityTangent = velocity - groundNormal * velocityNormal;

    // calculate tangent speed
    float tangentSpeed = velocityTangent.norm();

    if (tangentSpeed > 1e-3f) {
        vec3 tangentDir = velocityTangent / tangentSpeed;

        // calculate maximum static friction force
        float maxStaticFrictionForce = staticFrictionCoefficient * groundFrictionStrength / invMass;
        float maxStaticFrictionSpeed = maxStaticFrictionForce * timeStep;

        if (tangentSpeed <= maxStaticFrictionSpeed) {
            // static friction - completely stop tangential motion
            velocityTangent = vec3::Zero();
        }
        else {
            // dynamic friction - reduce tangential velocity
            float frictionForce = dynamicFrictionCoefficient * groundFrictionStrength / invMass;
            float frictionSpeed = frictionForce * timeStep;
            float newSpeed = std::max(0.0f, tangentSpeed - frictionSpeed);
            velocityTangent = tangentDir * newSpeed;
        }

        // recompose velocity
        velocity = groundNormal * velocityNormal + velocityTangent;
    }
}

void Collision::BuildAccelerationStructures(TetMesh& body, const Eigen::Matrix4f& worldMatrix) {
    auto& cache = softBodyCaches[&body];

    // calculate bounds
    vec3 minBound = vec3::Constant(std::numeric_limits<float>::max());
    vec3 maxBound = vec3::Constant(std::numeric_limits<float>::lowest());

    for (const auto& pos : body.prePositions) {
        vec3 worldPos = TransformPoint(worldMatrix, pos);
        for (int j = 0; j < 3; j++) {
            minBound[j] = std::min(minBound[j], worldPos[j]);
            maxBound[j] = std::max(maxBound[j], worldPos[j]);
        }
    }

    // add margin
    vec3 margin = vec3::Constant(collisionRadius * 2);
    minBound -= margin;
    maxBound += margin;

    vec3 center = (minBound + maxBound) * 0.5f;
    vec3 halfSize = (maxBound - minBound) * 0.5f;

    // create spatial hash
    cache.spatialHash = std::make_unique<SpatialHash>(collisionRadius * 2);

    // current position cache
    cache.lastPositions.resize(body.prePositions.size());

    // insert all vertices
    for (int i = 0; i < body.prePositions.size(); ++i) {
        vec3 worldPos = TransformPoint(worldMatrix, body.prePositions[i]);
        
        cache.spatialHash->insert(worldPos, i);
        cache.lastPositions[i] = worldPos;
    }

    // update connected compoments
    UpdateConnectedComponents(body, cache);

    cache.needsRebuild = false;
}

void Collision::UpdateAccelerationStructuresIncremental(TetMesh& body, const Eigen::Matrix4f& worldMatrix) {
    auto& cache = softBodyCaches[&body];

    if (!cache.spatialHash) {
        BuildAccelerationStructures(body, worldMatrix);
        return;
    }

    // incremental update for each vertex
    for (int i = 0; i < body.prePositions.size(); ++i) {
        vec3 worldPos = TransformPoint(worldMatrix, body.prePositions[i]);
        vec3& lastPos = cache.lastPositions[i];

        // check if position changed significantly
        if ((worldPos - lastPos).squaredNorm() > 0.0001f) {

            // update spatial hash
            cache.spatialHash->remove(lastPos, i);
            cache.spatialHash->insert(worldPos, i);

            lastPos = worldPos;
        }
    }

}

// BFS Flood Fill
void Collision::UpdateConnectedComponents(TetMesh& body, SoftBodyCache& cache) {
    size_t numVerts = body.prePositions.size();

    // if the size remains unchanged and has already been calculated, skip it
    if (cache.componentIDs.size() == numVerts && !cache.needsRebuild) {
        return;
    }

    cache.componentIDs.assign(numVerts, -1);

    // 1. build adjacency list
    std::vector<std::vector<int>> adj(numVerts);
    for (const auto& edge : body.edges) {
        if (edge.x() < numVerts && edge.y() < numVerts) {
            adj[edge.x()].push_back(edge.y());
            adj[edge.y()].push_back(edge.x());
        }
    }

    int currentComponentID = 0;

    // Traverse all vertices using BFS
    for (int i = 0; i < numVerts; ++i) {
        if (cache.componentIDs[i] != -1) continue; // already visited

        // start a new connected component
        std::queue<int> q;
        q.push(i);
        cache.componentIDs[i] = currentComponentID;

        while (!q.empty()) {
            int curr = q.front();
            q.pop();

            for (int neighbor : adj[curr]) {
                if (cache.componentIDs[neighbor] == -1) {
                    cache.componentIDs[neighbor] = currentComponentID;
                    q.push(neighbor);
                }
            }
        }

        currentComponentID++;
    }
}

void Collision::UpdateAccelerationStructures(TetMesh& softBody, const Eigen::Matrix4f& worldMatrix) {
    auto& cache = softBodyCaches[&softBody];

    if (cache.needsRebuild || !cache.spatialHash) {
        BuildAccelerationStructures(softBody, worldMatrix);
    }
    else {
        UpdateAccelerationStructuresIncremental(softBody, worldMatrix);

        if (cache.componentIDs.size() != softBody.prePositions.size()) {
            UpdateConnectedComponents(softBody, cache);
        }
    }
}

void Collision::RebuildAccelerationStructures(TetMesh& softBody, const Eigen::Matrix4f& worldMatrix) {
    auto& cache = softBodyCaches[&softBody];
    cache.needsRebuild = true;
    UpdateAccelerationStructures(softBody, worldMatrix);
}