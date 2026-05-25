#ifndef __MESH_H__
#define __MESH_H__

#include <map>
#include <stdexcept>

#include "../common/common.h"

class ObjMesh {
    REFLECT_FRIEND
public:
    // mesh properties(reference Unity Mesh)
    std::vector<vec3> vertices; 
    std::vector<vec3> normals;
    std::vector<vec2> uv;
    std::vector<vec2> uv2;
    std::vector<vec4> tangents;
    std::vector<vec4> colors;
    std::vector<int> triangles;
    struct SubMesh {       // support multi-texture
        int startIndex;    // start index
        int indexCount;    // number of index
        int materialIndex; // material index
    };
    std::vector<SubMesh> subMeshes;


    ObjMesh() = default;
    ~ObjMesh() = default;

    // clear all data
    void Clear();

    // set vertex array
    void SetVertices(const std::vector<vec3>& newVertices);

    // set nornmal array
    void SetNormals(const std::vector<vec3>& newNormals);

    // set uv array
    void SetUVs(int channel, const std::vector<vec2>& newUVs);

    // set tengent array
    void SetTangents(const std::vector<vec4>& newTangents);

    // set vertex color
    void SetColors(const std::vector<vec4>& newColors);

    // set triangle index
    void SetTriangles(const std::vector<int>& newTriangles, int subMeshIndex = 0);

    /// <summary>
    /// compute derived data
    /// </summary>
    // calculate normals
    void RecalculateNormals();

    // calculate tangents
    void RecalculateTangents();

    // calculate AABB
    struct Bounds {
        vec3 center;    // bounding box center
        vec3 extents;   // bounding box extents (extents = size / 2)
        vec3 min;       // min point
        vec3 max;       // max point
    };

    Bounds CalculateBounds() const;

    // apply transform to all vertices
    void Transform(const mat4& matrix);

    // verify data
    // heck mesh data is valid
    bool IsValid() const;

    // help function
    // get submesh count
    int GetSubMeshCount() const {
        return subMeshes.size();
    }

    // get vertex count
    int GetVertexCount() const {
        return vertices.size();
    }

    int GetNormalCount() const {
        return normals.size();
    }

    // get triangle count
    int GetTriangleCount() const {
        return triangles.size() / 3;
    }

    // debug info, print mesh data information
    void PrintInfo() const;

};

class TetMesh {
    REFLECT_FRIEND
public:
    std::vector<vec3> positions;       // vertices of the tetrahedron mesh
    std::vector<int4> tetrahedrons;    // tetrahedrons of the mesh, each tetrahedron is represented by 4 indices of the vertices in the Positions list
    std::vector<int2> edges;           // edges of the mesh, each edge is represented by 2 indices of the vertices in the Positions list
    std::vector<int3> triangle;        // triangles of the mesh, each triangle is represented by 3 indices of the vertices in the Positions list
    std::vector<vec3> Normals;     

    std::vector<vec3> center;          // tetrahedron center
    std::vector<vec4> centerDistances; // tetrahedron center distance (for energy coonstraint) 



    std::vector<vec3> prePositions;   
    std::vector<vec3> velocities;
    std::vector<vec3> forces;
    std::vector<real> volumes;
    std::vector<real> distances;
    real mass;
    real invMass;


    
    // adjacency data
    struct FaceAdjacency {
        int neighborTet;  // index of adjacent tetrahedron, -1 indicates boundary (no neighbor)
        int localFaceIdx; // this indicates which local face (0-3) of the neighboring tetrahedron this adjacent face corresponds to
        bool isBoundary;  // whether it is a boundary surface
    };
    std::vector<std::array<FaceAdjacency, 4>> adjacency; // each tetrahedron has adjacency information for 4 faces




    // XPBD
    //std::vector<real> edgeLambdas;   // size = edges.size()
    //std::vector<real> volLambdas;    // szie = tetrahedrons.size()
    //std::vector<real> energyLambdas; // size = tetrahedrons.size()


    real GetTetVolume(int tetIndex) {
        vec3 v0 = positions[tetrahedrons[tetIndex].x()];
        vec3 v1 = positions[tetrahedrons[tetIndex].y()];
        vec3 v2 = positions[tetrahedrons[tetIndex].z()];
        vec3 v3 = positions[tetrahedrons[tetIndex].w()];

        return abs((v0 - v3).dot((v1 - v3).cross(v2 - v3))) / 6.0;
    }

    real GetEdgeLength(int edgeIndex) {
        vec3 v0 = positions[edges[edgeIndex].x()];
        vec3 v1 = positions[edges[edgeIndex].y()];

        return (v0 - v1).norm();
    }

    vec3 GetCenter(int tetIndex) {
        vec3 v0 = positions[tetrahedrons[tetIndex].x()];
        vec3 v1 = positions[tetrahedrons[tetIndex].y()];
        vec3 v2 = positions[tetrahedrons[tetIndex].z()];
        vec3 v3 = positions[tetrahedrons[tetIndex].w()];

        vec3 p0 = v0 * mass + v1 * mass + v2 * mass + v3 * mass;
        p0 /= mass + mass + mass + mass;

        return p0;
    }

    vec4 GetCenterDistance(int tetIndex) {
        vec3 v0 = positions[tetrahedrons[tetIndex].x()];
        vec3 v1 = positions[tetrahedrons[tetIndex].y()];
        vec3 v2 = positions[tetrahedrons[tetIndex].z()];
        vec3 v3 = positions[tetrahedrons[tetIndex].w()];

        vec3 p0 = center[tetIndex];
        real d0 = (v0 - p0).norm();
        real d1 = (v1 - p0).norm();
        real d2 = (v2 - p0).norm();
        real d3 = (v3 - p0).norm();

        return vec4(d0, d1, d2, d3);
    }

};

struct BarycentricData {
    int tetIndex;       // tetrahedron index
    int4 vertexIndices; // tetrahedron vertex indices of four vertices
    vec4 weights;       // barycentric weights of four vertices
};

struct SoftBodyMeshData {
    ObjMesh obj_mesh;                         // obj mesh
    std::vector<BarycentricData> barycentric; // center coordinate data list
};



struct EdgeInfo {
    unsigned int index;         // index
    unsigned int vertices[2];   // vertices indices
    unsigned int childEdges[2]; // child edge indices
    bool isSplit;               // flag bit, indicating whether the original edge has been cut or not 
};




// global search function
BarycentricData FindContainingTetrahedron(
    const TetMesh& tetMesh, // tet mesh data 
    const vec3& point       // query point
);


struct VertexKey {
    vec3 position; // local space
    bool isOnCuttingPlane; // is on cutting plane

    bool operator==(const VertexKey& other) const {
        return (position - other.position).norm() < 1e-6 && isOnCuttingPlane == other.isOnCuttingPlane;
    }
};

struct VertexKeyHash {
    size_t operator()(const VertexKey& key) const {
        size_t h1 = std::hash<float>()(key.position.x());
        size_t h2 = std::hash<float>()(key.position.y());
        size_t h3 = std::hash<float>()(key.position.z());
        size_t h4 = std::hash<bool>()(key.isOnCuttingPlane);
        return ((h1 ^ (h2 << 1)) >> 1) ^ (h3 << 1) ^ (h4 << 2);
    }
};

REFLECT_BEGIN(ObjMesh::SubMesh)
    REFLECT_FIELD(startIndex, Reflection::Meta::ReadOnly())
    REFLECT_FIELD(indexCount, Reflection::Meta::ReadOnly())
    REFLECT_FIELD(materialIndex, Reflection::Meta::ReadOnly())
REFLECT_END()

REFLECT_BEGIN(ObjMesh)
    REFLECT_FIELD(vertices)
    REFLECT_FIELD(normals)
    REFLECT_FIELD(tangents)
    REFLECT_FIELD(triangles)
    REFLECT_FIELD(uv)
    REFLECT_FIELD(uv2)
    REFLECT_FIELD(colors)
    REFLECT_FIELD(subMeshes)

    REFLECT_PROPERTY(SubMeshCount, GetSubMeshCount)
    REFLECT_PROPERTY(VertexCount, GetVertexCount)
    REFLECT_PROPERTY(NormalCount, GetNormalCount)
    REFLECT_PROPERTY(TriangleCount, GetTriangleCount)

    //REFLECT_METHOD(CalculateBounds)
    //REFLECT_METHOD(IsValid)
REFLECT_END()

REFLECT_BEGIN(TetMesh)
    REFLECT_FIELD(positions)
    REFLECT_FIELD(tetrahedrons)
    REFLECT_FIELD(edges)
    REFLECT_FIELD(triangle)
    REFLECT_FIELD(Normals)

    REFLECT_FIELD(center)
    REFLECT_FIELD(centerDistances)
    REFLECT_FIELD(prePositions)
    REFLECT_FIELD(velocities)
    REFLECT_FIELD(forces)

    REFLECT_FIELD(volumes)
    REFLECT_FIELD(distances)
    REFLECT_FIELD(mass)
    REFLECT_FIELD(invMass)

    //REFLECT_METHOD(GetTetVolume)
    //REFLECT_METHOD(GetEdgeLength)
    //REFLECT_METHOD(GetCenter)
    //REFLECT_METHOD(GetCenterDistance)
REFLECT_END()

#endif