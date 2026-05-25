#include "mesh_render.h"

#include <unordered_set>

void ObjRender::CreateBuffers(const ObjMesh& mesh, GLuint& vao, GLuint& vbo, GLuint& ebo) {
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glGenBuffers(1, &ebo);

    glBindVertexArray(vao);

    std::vector<real> vertexData;
    for (size_t i = 0; i < mesh.vertices.size(); i++) {
        const vec3& pos = mesh.vertices[i];
        vertexData.push_back(pos.x());
        vertexData.push_back(pos.y());
        vertexData.push_back(pos.z());

        const vec3& normal = (i < mesh.normals.size()) ? mesh.normals[i] : vec3::Zero();
        vertexData.push_back(normal.x());
        vertexData.push_back(normal.y());
        vertexData.push_back(normal.z());

        const vec2& uv = (i < mesh.uv.size()) ? mesh.uv[i] : vec2::Zero();
        vertexData.push_back(uv.x());
        vertexData.push_back(uv.y());
    }

    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, vertexData.size() * sizeof(real), vertexData.data(), GL_DYNAMIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, mesh.triangles.size() * sizeof(int), mesh.triangles.data(), GL_DYNAMIC_DRAW);

    const GLsizei stride = (3 + 3 + 2) * sizeof(real);
    glVertexAttribPointer(0, 3, GLREAL, GL_FALSE, stride, (void*)0);
    glEnableVertexAttribArray(0);

    glVertexAttribPointer(1, 3, GLREAL, GL_FALSE, stride, (void*)(3 * sizeof(real)));
    glEnableVertexAttribArray(1);

    glVertexAttribPointer(2, 2, GLREAL, GL_FALSE, stride, (void*)(6 * sizeof(real)));
    glEnableVertexAttribArray(2);

    // unbind
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);
}

void ObjRender::UpdateVertexBuffer(ObjMesh& mesh, GLuint& vbo, GLuint& ebo) {
    glBindBuffer(GL_ARRAY_BUFFER, vbo);

    GLint vboSize = 0;
    glGetBufferParameteriv(GL_ARRAY_BUFFER, GL_BUFFER_SIZE, &vboSize);
    size_t requiredVboSize = mesh.vertices.size() * 8 * sizeof(real); // 8 real
    if (vboSize < static_cast<GLint>(requiredVboSize)) {
        glBufferData(GL_ARRAY_BUFFER, requiredVboSize, nullptr, GL_DYNAMIC_DRAW);
    }

    real* vboData = (real*)glMapBuffer(GL_ARRAY_BUFFER, GL_WRITE_ONLY);
    if (vboData != nullptr) {
        for (size_t i = 0; i < mesh.vertices.size(); ++i) {
            const auto& pos = mesh.vertices[i];
            const auto& normal = mesh.normals[i];
            const auto& uv = mesh.uv.size() > i ? mesh.uv[i] : vec2(0.0, 0.0);

            size_t vertexOffset = i * 8;
            // position(x / y / z)
            vboData[vertexOffset + 0] = pos.x();
            vboData[vertexOffset + 1] = pos.y();
            vboData[vertexOffset + 2] = pos.z();
            // normal(nx / ny / nz)
            vboData[vertexOffset + 3] = normal.x();
            vboData[vertexOffset + 4] = normal.y();
            vboData[vertexOffset + 5] = normal.z();
            // uv（u / v）
            vboData[vertexOffset + 6] = uv.x();
            vboData[vertexOffset + 7] = uv.y();
        }
        // unmap (check)
        if (glUnmapBuffer(GL_ARRAY_BUFFER) == GL_FALSE) {
            throw std::runtime_error("UpdateVertexBuffer: VBO unmap failed (data corruption)");
        }
    }
    else {
        throw std::runtime_error("UpdateVertexBuffer: VBO map failed (out of memory?)");
    }
    glBindBuffer(GL_ARRAY_BUFFER, 0);


    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
    if (!mesh.triangles.empty()) {
        glBufferData(GL_ELEMENT_ARRAY_BUFFER,
            mesh.triangles.size() * sizeof(int),
            mesh.triangles.data(),
            GL_DYNAMIC_DRAW);
    }
    else {
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, 1, nullptr, GL_DYNAMIC_DRAW);
    }
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
}





void TetRender::CreatePointBuffers(const TetMesh& mesh, GLuint& vao, GLuint& vbo) {
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);

    glBindVertexArray(vao);

    // create vertex data (positions)
    std::vector<real> vertexData;
    vertexData.reserve(mesh.positions.size() * 3);

    for (const auto& pos : mesh.positions) {
        vertexData.push_back(pos.x());
        vertexData.push_back(pos.y());
        vertexData.push_back(pos.z());
    }

    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, vertexData.size() * sizeof(real), vertexData.data(), GL_DYNAMIC_DRAW);

    // position propertices
    glVertexAttribPointer(0, 3, GLREAL, GL_FALSE, 3 * sizeof(real), (void*)0);
    glEnableVertexAttribArray(0);

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);
}

void TetRender::CreateWireframeBuffers(const TetMesh& mesh, GLuint& vao, GLuint& vbo, GLuint& ebo) {
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glGenBuffers(1, &ebo);

    glBindVertexArray(vao);

    // create vertex data (position)
    std::vector<real> vertexData;
    vertexData.reserve(mesh.positions.size() * 3);

    for (const auto& pos : mesh.positions) {
        vertexData.push_back(pos.x());
        vertexData.push_back(pos.y());
        vertexData.push_back(pos.z());
    }

    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, vertexData.size() * sizeof(real), vertexData.data(), GL_DYNAMIC_DRAW);

    // indices (edge)
    std::vector<unsigned int> indices;
    indices.reserve(mesh.edges.size() * 2);

    for (const auto& edge : mesh.edges) {
        indices.push_back(static_cast<unsigned int>(edge.x()));
        indices.push_back(static_cast<unsigned int>(edge.y()));
    }

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.size() * sizeof(unsigned int), indices.data(), GL_DYNAMIC_DRAW);

    // position
    glVertexAttribPointer(0, 3, GLREAL, GL_FALSE, 3 * sizeof(real), (void*)0);
    glEnableVertexAttribArray(0);

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);
}

void TetRender::UpdateVertexBuffer(const TetMesh& mesh, GLuint& vbo, GLuint& ebo) {
    glBindBuffer(GL_ARRAY_BUFFER, vbo);

    GLint vboSize = 0;
    glGetBufferParameteriv(GL_ARRAY_BUFFER, GL_BUFFER_SIZE, &vboSize);

    size_t requiredVboSize = mesh.positions.size() * 3 * sizeof(real);

    if (vboSize < static_cast<GLint>(requiredVboSize)) {
        // LOG_INFO("[TetLoader] VBO size insufficient, reallocating (current: %d, required: %zu)", vboSize, requiredVboSize);
        glBufferData(GL_ARRAY_BUFFER, requiredVboSize, nullptr, GL_DYNAMIC_DRAW);

        //GLenum err = glGetError();
        //if (err != GL_NO_ERROR) {
        //    glBindBuffer(GL_ARRAY_BUFFER, 0);
        //    throw std::runtime_error("UpdateVertexBuffer: VBO reallocate failed (GL error: " + std::to_string(err) + ")");
        //}
    }

    real* vboData = (real*)glMapBuffer(GL_ARRAY_BUFFER, GL_WRITE_ONLY);
    if (vboData != nullptr) {
        for (size_t i = 0; i < mesh.positions.size(); ++i) {
            const auto& pos = mesh.positions[i];
            size_t vertexOffset = i * 3;

            vboData[vertexOffset + 0] = pos.x();
            vboData[vertexOffset + 1] = pos.y();
            vboData[vertexOffset + 2] = pos.z();
        }

        if (glUnmapBuffer(GL_ARRAY_BUFFER) == GL_FALSE) {
            glBindBuffer(GL_ARRAY_BUFFER, 0);
            throw std::runtime_error("UpdateVertexBuffer: VBO unmap failed (data corruption)");
        }
    }
    else {
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        throw std::runtime_error("UpdateVertexBuffer: VBO map failed (out of memory?)");
    }
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    if (ebo != 0) {
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);

        std::vector<unsigned int> edgeIndices;
        edgeIndices.reserve(mesh.edges.size() * 2);
        for (const auto& edge : mesh.edges) {
            edgeIndices.push_back(static_cast<unsigned int>(edge.x()));
            edgeIndices.push_back(static_cast<unsigned int>(edge.y()));
        }

        if (!edgeIndices.empty()) {
            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                edgeIndices.size() * sizeof(unsigned int),
                edgeIndices.data(),
                GL_DYNAMIC_DRAW);
        }
        else {
            glBufferData(GL_ELEMENT_ARRAY_BUFFER, 1, nullptr, GL_DYNAMIC_DRAW);
        }

        //GLenum err = glGetError();
        //if (err != GL_NO_ERROR) {
        //    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
        //    throw std::runtime_error("UpdateVertexBuffer: EBO update failed (GL error: " + std::to_string(err) + ")");
        //}

        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    }

}

void TetRender::GenerateTopology(TetMesh& mesh) {
    // generate unique edge and triangle
    std::unordered_set<EdgeKey, EdgeKeyHash> uniqueEdges;
    std::unordered_set<TriangleKey, TriangleKeyHash> uniqueTriangles;
    for (const auto& tet : mesh.tetrahedrons) {
        EdgeKey edges[6] = {
            {tet.x(), tet.y()},
            {tet.x(), tet.z()},
            {tet.x(), tet.w()},
            {tet.y(), tet.z()},
            {tet.y(), tet.w()},
            {tet.z(), tet.w()}
        };
        for (const auto& edge : edges) {
            uniqueEdges.insert(edge);
        }

        TriangleKey triangles[4] = {
            {tet.x(), tet.y(), tet.z()},
            {tet.x(), tet.y(), tet.w()},
            {tet.x(), tet.z(), tet.w()},
            {tet.y(), tet.z(), tet.w()}
        };
        for (const auto& tri : triangles) {
            uniqueTriangles.insert(tri);
        }
    }

    mesh.edges.clear();
    mesh.edges.reserve(uniqueEdges.size());
    for (const auto& edge : uniqueEdges) {
        mesh.edges.emplace_back(int2(edge.v0_idx, edge.v1_idx));
    }

    mesh.triangle.clear();
    mesh.triangle.reserve(uniqueTriangles.size());
    for (const auto& tri : uniqueTriangles) {
        mesh.triangle.emplace_back(int3(tri.v0_idx, tri.v1_idx, tri.v2_idx));
    }

    // calculate normals
    mesh.Normals.clear();
    mesh.Normals.resize(mesh.triangle.size());
#pragma omp parallel for
    for (int i = 0; i < mesh.triangle.size(); ++i) {
        const vec3& v0 = mesh.positions[mesh.triangle[i].x()];
        const vec3& v1 = mesh.positions[mesh.triangle[i].y()];
        const vec3& v2 = mesh.positions[mesh.triangle[i].z()];

        vec3 edge1 = v1 - v0;
        vec3 edge2 = v2 - v0;
        vec3 normal = edge1.cross(edge2);

        if (normal.squaredNorm() > 1e-12) {
            normal.normalize();
        }

        mesh.Normals[i] = normal;
    }

}



inline void hash_combine(std::size_t& seed, int v) {
    seed ^= std::hash<int>{}(v)+0x9e3779b9 + (seed << 6) + (seed >> 2);
}
void TetRender::ComputeTetAdjacency(TetMesh& mesh) {
    if (mesh.tetrahedrons.empty()) return;

    size_t numTets = mesh.tetrahedrons.size();
    mesh.adjacency.clear();
    mesh.adjacency.resize(numTets);

    // 初始化所有邻接为 -1 (边界)
    #pragma omp parallel for
    for (int i = 0; i < static_cast<int>(numTets); ++i) {
        for (int j = 0; j < 4; ++j) {
            mesh.adjacency[i][j] = { -1, -1, true };
        }
    }

    // face hash structure
    struct FaceKey {
        int v[3];

        FaceKey(int a, int b, int c) {
            v[0] = a; v[1] = b; v[2] = c;
            std::sort(v, v + 3);
        }

        bool operator==(const FaceKey& other) const {
            return v[0] == other.v[0] &&
                v[1] == other.v[1] &&
                v[2] == other.v[2];
        }

    };

    struct FaceKeyHash {
        size_t operator()(const FaceKey& key) const {
            size_t seed = 0;
            hash_combine(seed, key.v[0]);
            hash_combine(seed, key.v[1]);
            hash_combine(seed, key.v[2]);
            return seed;
        }
    };

    // mapping table: Face -> (tetrahedron Index, Local Index of the Face in the Tetrahedron, 0-3)
    std::unordered_map<FaceKey, std::pair<int, int>, FaceKeyHash> faceToTetMap;
    faceToTetMap.reserve(numTets * 4);

    // combination of vertices on the four faces of a tetrahedron (corresponding to the standard order of logic such as GetTetVolume in mesh.h)
    // face 0: 0-1-2 (diagonal vertex 3)
    // face 1: 0-2-3 (diagonal vertex 1) -> Note: To ensure that the normals are facing outward or consistent, the order may vary, but FaceKey will sort them, so focus on the combination here
    // face 2: 0-3-1 (diagonal vertex 2)
    // face 3: 1-2-3 (diagonal vertex 0)
    const int faceVertexIndices[4][3] = {
        {0, 1, 2}, // Face 0
        {0, 2, 3}, // Face 1
        {0, 3, 1}, // Face 2
        {1, 2, 3}  // Face 3
    };

    for (int tetIdx = 0; tetIdx < static_cast<int>(numTets); tetIdx++) {
        const int4& tet = mesh.tetrahedrons[tetIdx];

        for (int faceIdx = 0; faceIdx < 4; faceIdx++) {
            int v0 = tet[faceVertexIndices[faceIdx][0]];
            int v1 = tet[faceVertexIndices[faceIdx][1]];
            int v2 = tet[faceVertexIndices[faceIdx][2]];

            FaceKey faceKey(v0, v1, v2);

            auto it = faceToTetMap.find(faceKey);
            if (it == faceToTetMap.end()) {
                // this is the first time I've encountered this dish, so I'll record it
                faceToTetMap[faceKey] = { tetIdx, faceIdx };
            }
            else {
                // meeting this face for the second time indicates that I have found my neighbor
                int neighborTetIdx = it->second.first;
                int neighborFaceIdx = it->second.second;

                // record bidirectional adjacency relationships
                mesh.adjacency[tetIdx][faceIdx].neighborTet = neighborTetIdx;
                mesh.adjacency[tetIdx][faceIdx].localFaceIdx = neighborFaceIdx;
                mesh.adjacency[tetIdx][faceIdx].isBoundary = false;

                mesh.adjacency[neighborTetIdx][neighborFaceIdx].neighborTet = tetIdx;
                mesh.adjacency[neighborTetIdx][neighborFaceIdx].localFaceIdx = faceIdx;
                mesh.adjacency[neighborTetIdx][neighborFaceIdx].isBoundary = false;

                // after processing a pair, remove it from the map to keep the map as small as possible
                faceToTetMap.erase(it);
            }
        }
    }

}

void TetRender::ComputeTetProperties(TetMesh& mesh) {
    mesh.center.clear();
    mesh.centerDistances.clear();
    mesh.volumes.clear();
    mesh.distances.clear();

    mesh.center.resize(mesh.tetrahedrons.size());
    mesh.centerDistances.resize(mesh.tetrahedrons.size());
    mesh.volumes.resize(mesh.tetrahedrons.size());
    mesh.distances.resize(mesh.edges.size());


#pragma omp parallel
    {
#pragma omp for nowait
        for (int i = 0; i < mesh.tetrahedrons.size(); ++i) {
            // center
            mesh.center[i] = mesh.GetCenter(i);

            // center distance
            mesh.centerDistances[i] = mesh.GetCenterDistance(i);

            // volume
            mesh.volumes[i] = mesh.GetTetVolume(i);
        }

        // distance
#pragma omp for
        for (int i = 0; i < mesh.edges.size(); ++i) {
            mesh.distances[i] = mesh.GetEdgeLength(i);
        }
    }
}

void TetRender::InitializePhysicsProperties(TetMesh& mesh) {
    size_t size = mesh.positions.size();
    mesh.prePositions.resize(size, vec3::Zero());
    mesh.velocities.resize(size, vec3::Zero());
    mesh.forces.resize(size, vec3::Zero());

    // XPBD
    //mesh.edgeLambdas.resize(mesh.edges.size(), 0.0);
    //mesh.volLambdas.resize(mesh.tetrahedrons.size(), 0.0);
    //mesh.energyLambdas.resize(mesh.tetrahedrons.size(), 0.0);
}