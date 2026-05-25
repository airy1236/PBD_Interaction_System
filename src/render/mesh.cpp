#include "mesh.h"

// clear all data
void ObjMesh::Clear() {
    vertices.clear();
    normals.clear();
    uv.clear();
    uv2.clear();
    tangents.clear();
    colors.clear();
    triangles.clear();
    subMeshes.clear();
}


/// <summary>
/// vertex data options
/// </summary>

// set vertex array
void ObjMesh::SetVertices(const std::vector<vec3>& newVertices) {
    vertices = newVertices;
    // clear data of dependent vertices, avoid data inconsistency
    if (normals.size() > vertices.size()) normals.resize(vertices.size());
    if (uv.size() > vertices.size()) uv.resize(vertices.size());
    if (colors.size() > vertices.size()) colors.resize(vertices.size());
}

// set nornmal array
void ObjMesh::SetNormals(const std::vector<vec3>& newNormals) {
    if (newNormals.size() != vertices.size()) {
        throw std::invalid_argument("Normals count must match vertices count");
    }
    normals = newNormals;
}

// set uv array
void ObjMesh::SetUVs(int channel, const std::vector<vec2>& newUVs) {
    if (newUVs.size() != vertices.size()) {
        throw std::invalid_argument("UVs count must match vertices count");
    }
    if (channel == 0) {
        uv = newUVs;
    }
    else if (channel == 1) {
        uv2 = newUVs;
    }
    else {
        throw std::out_of_range("Only UV channel 0 and 1 are supported");
    }
}

// set tengent array
void ObjMesh::SetTangents(const std::vector<vec4>& newTangents) {
    if (newTangents.size() != vertices.size()) {
        throw std::invalid_argument("Tangents count must match vertices count");
    }
    tangents = newTangents;
}

// set vertex color
void ObjMesh::SetColors(const std::vector<vec4>& newColors) {
    if (newColors.size() != vertices.size()) {
        throw std::invalid_argument("Colors count must match vertices count");
    }
    colors = newColors;
}

// set triangle index
void ObjMesh::SetTriangles(const std::vector<int>& newTriangles, int subMeshIndex) {
    if (subMeshIndex < 0) {
        throw std::invalid_argument("Submesh index cannot be negative");
    }

    // make sure submesh exist
    if (subMeshIndex >= static_cast<int>(subMeshes.size())) {
        subMeshes.resize(subMeshIndex + 1);
    }

    // compute submesh range of index
    SubMesh& subMesh = subMeshes[subMeshIndex];
    subMesh.startIndex = static_cast<int>(triangles.size());
    subMesh.indexCount = static_cast<int>(newTriangles.size());
    subMesh.materialIndex = 0; // default material index

    // add data index
    triangles.insert(triangles.end(), newTriangles.begin(), newTriangles.end());

    // verify index
    for (int idx : newTriangles) {
        if (idx < 0 || idx >= static_cast<int>(vertices.size())) {
            throw std::out_of_range("Triangle index out of vertices range");
        }
    }
}

/// <summary>
/// derived data calculation
/// </summary>
// calculate normals
void ObjMesh::RecalculateNormals() {
    if (vertices.empty() || triangles.empty()) {
        throw std::runtime_error("No vertices or triangles to calculate normals");
    }
    
    // reset normal
    normals.assign(vertices.size(), vec3::Zero());

    #pragma omp parallel for
    for (size_t i = 0; i < triangles.size(); i += 3) {
        int i0 = triangles[i];
        int i1 = triangles[i + 1];
        int i2 = triangles[i + 2];

        if (i0 >= static_cast<int>(vertices.size()) || i1 >= static_cast<int>(vertices.size()) || i2 >= static_cast<int>(vertices.size())) {
            continue;
        }

        const vec3& v0 = vertices[i0];
        const vec3& v1 = vertices[i1];
        const vec3& v2 = vertices[i2];

        vec3 edge1 = v1 - v0;
        vec3 edge2 = v2 - v0;
        vec3 faceNormal = edge1.cross(edge2);

        real area = faceNormal.norm();
        if (area < 1e-6f) continue;

        faceNormal.normalize();

        normals[i0] += faceNormal;
        normals[i1] += faceNormal;
        normals[i2] += faceNormal;
    }

    // normalize
    for (auto& normal : normals) {
        if (normal.squaredNorm() > 1e-6f) {
            normal.normalize();
        }
        else {
            normal = vec3(0.0f, 1.0f, 0.0f);
        }
    }

}

void ObjMesh::RecalculateTangents() {
    if (vertices.empty() || normals.empty() || uv.empty() || triangles.empty()) {
        throw std::runtime_error("Need vertices, normals, UVs and triangles to calculate tangents");
    }

    tangents.assign(vertices.size(), vec4::Zero());

    std::vector<vec3> tan1(vertices.size(), vec3::Zero());
    std::vector<vec3> tan2(vertices.size(), vec3::Zero());

    for (size_t i = 0; i < triangles.size(); i += 3) {
        int i0 = triangles[i];
        int i1 = triangles[i + 1];
        int i2 = triangles[i + 2];

        // check indices
        if (i0 >= static_cast<int>(vertices.size()) || i1 >= static_cast<int>(vertices.size()) || i2 >= static_cast<int>(vertices.size())) {
            continue;
        }

        const vec3& v0 = vertices[i0];
        const vec3& v1 = vertices[i1];
        const vec3& v2 = vertices[i2];

        const vec2& uv0 = uv[i0];
        const vec2& uv1 = uv[i1];
        const vec2& uv2 = uv[i2];

        // edge vector
        vec3 deltaPos1 = v1 - v0;
        vec3 deltaPos2 = v2 - v0;

        // delta uv
        vec2 deltaUV1 = uv1 - uv0;
        vec2 deltaUV2 = uv2 - uv0;

        // tangent space
        real determinant = deltaUV1.x() * deltaUV2.y() - deltaUV1.y() * deltaUV2.x();
        if (std::fabs(determinant) < 1e-6f) {
            continue;
        }

        real r = 1.0f / determinant;
        vec3 t = (deltaPos1 * deltaUV2.y() - deltaPos2 * deltaUV1.y()) * r;
        vec3 b = (deltaPos2 * deltaUV1.x() - deltaPos1 * deltaUV2.x()) * r;

        tan1[i0] += t;
        tan1[i1] += t;
        tan1[i2] += t;

        tan2[i0] += b;
        tan2[i1] += b;
        tan2[i2] += b;
    }

    for (size_t i = 0; i < vertices.size(); ++i) {
        const vec3& n = normals[i];
        vec3& t = tan1[i];

        // Gram-Schmidt
        vec3 tangent = (t - n * n.dot(t));
        real tangentLength = tangent.norm();

        if (tangentLength > 1e-6f) {
            tangent.normalize();
            real w = (n.cross(t).dot(tan2[i]) < 0.0f) ? -1.0f : 1.0f;
            tangents[i] = vec4(tangent.x(), tangent.y(), tangent.z(), w);
        }
        else {
            tangents[i] = vec4(1.0f, 0.0f, 0.0f, 1.0f);
        }
    }
}

// calculate bouding box
ObjMesh::Bounds ObjMesh::CalculateBounds() const {
    if (vertices.empty()) {
        return { vec3::Zero(), vec3::Zero(), vec3::Zero(), vec3::Zero() };
    }

    vec3 minVec = vertices[0];
    vec3 maxVec = vertices[0];

    for (const auto& v : vertices) {
        minVec = minVec.cwiseMin(v);
        maxVec = maxVec.cwiseMax(v);
    }

    Bounds bounds;
    bounds.min = minVec;
    bounds.max = maxVec;
    bounds.center = (minVec + maxVec) * 0.5f;
    bounds.extents = (maxVec - minVec) * 0.5f;

    return bounds;
}

// mesh transform
void ObjMesh::Transform(const mat4& matrix) {
    bool isAffine = (matrix(3, 0) == 0.0f && matrix(3, 1) == 0.0f &&
        matrix(3, 2) == 0.0f && matrix(3, 3) == 1.0f);

    for (auto& v : vertices) {
        vec4 homo = v.homogeneous();
        vec4 transformed = matrix * homo;

        if (!isAffine && std::abs(transformed.w()) > 1e-6f) {
            transformed /= transformed.w();
        }

        v = transformed.head<3>();
    }

    if (!normals.empty()) {
        mat4 normalMatrix = matrix.inverse().transpose();

        for (auto& n : normals) {
            vec4 normal4(n.x(), n.y(), n.z(), 0.0f);
            vec4 transformedNormal = normalMatrix * normal4;
            n = transformedNormal.head<3>().normalized();
        }
    }

    if (!tangents.empty() && !normals.empty()) {
        mat4 normalMatrix = matrix.inverse().transpose();

        for (auto& t : tangents) {
            vec4 tangent4(t.x(), t.y(), t.z(), 0.0f);
            vec4 transformedTangent = normalMatrix * tangent4;

            vec3 newTangent = transformedTangent.head<3>().normalized();
            t.x() = newTangent.x();
            t.y() = newTangent.y();
            t.z() = newTangent.z();
        }
    }
}

// verify data
bool ObjMesh::IsValid() const {
    if (vertices.empty()) return false;

    if (triangles.size() % 3 != 0) return false;

    for (int idx : triangles) {
        if (idx < 0 || idx >= static_cast<int>(vertices.size())) {
            return false;
        }
    }

    if (!normals.empty() && normals.size() != vertices.size()) return false;
    if (!uv.empty() && uv.size() != vertices.size()) return false;
    if (!uv2.empty() && uv2.size() != vertices.size()) return false;
    if (!tangents.empty() && tangents.size() != vertices.size()) return false;
    if (!colors.empty() && colors.size() != vertices.size()) return false;

    // check submesh index range
    for (const auto& subMesh : subMeshes) {
        if (subMesh.startIndex < 0 ||
            subMesh.indexCount < 0 ||
            subMesh.startIndex + subMesh.indexCount > static_cast<int>(triangles.size())) {
            return false;
        }
    }

    return true;
}

// debug info
void ObjMesh::PrintInfo() const {

    LOG_INFO("=== Mesh Information ===");
    LOG_INFO("Vertices: %d", GetVertexCount());
    LOG_INFO("Normals: %d", GetNormalCount());
    LOG_INFO("Triangles: %d", GetTriangleCount());
    LOG_INFO("SubMeshes: %d", GetSubMeshCount());

    if (IsValid()) {
        LOG_INFO("Mesh is VALID");
    }
    else {
        LOG_INFO("Mesh is INVALID");
    }

    Bounds bounds = CalculateBounds();
    LOG_INFO("Bounds:");
    LOG_INFO("  Min: (%d, %d, %d)", bounds.min.x(), bounds.min.y(), bounds.min.z());
    LOG_INFO("  Max: (%d, %d, %d)", bounds.max.x(), bounds.max.y(), bounds.max.z());
    LOG_INFO("  Center: (%d, %d, %d)", bounds.center.x(), bounds.center.y(), bounds.center.z());
    LOG_INFO("  Extents: (%d, %d, %d)", bounds.extents.x(), bounds.extents.y(), bounds.extents.z());

    // print submesh information
    LOG_INFO("\nSubMeshes:");
    for (size_t i = 0; i < subMeshes.size(); ++i) {
        const SubMesh& sm = subMeshes[i];
        LOG_INFO("  [%d] Start=%d, Count=%d, Triangles=%d, Material=%d", 
            sm.startIndex, sm.indexCount, (sm.indexCount / 3), sm.materialIndex);
    }

    // print statistical data
    LOG_INFO("\nData Statistics:");
    LOG_INFO("  Normals: %s", (normals.empty() ? "No" : "Yes"));
    LOG_INFO("  UVs (Channel 0): %s", (uv.empty() ? "No" : "Yes"));
    LOG_INFO("  UVs (Channel 1): %s", (uv2.empty() ? "No" : "Yes"));
    LOG_INFO("  Tangents: %s", (tangents.empty() ? "No" : "Yes"));
    LOG_INFO("  Colors: %s", (colors.empty() ? "No" : "Yes"));
}



// global search function
bool TryBarycentricInTet(
    const TetMesh& tetMesh,    // tet mesh data
    const int4& tet,           // tet vertex indices
    const vec3& point,         // query point
    std::vector<real>& weights // output weights
) {
    weights.resize(4, 0.0);

    const vec3& a = tetMesh.positions[tet.x()];
    const vec3& b = tetMesh.positions[tet.y()];
    const vec3& c = tetMesh.positions[tet.z()];
    const vec3& d = tetMesh.positions[tet.w()];

    mat3f M = mat3f::Zero();
    M.col(0) = (b - a).cast<float>();
    M.col(1) = (c - a).cast<float>();
    M.col(2) = (d - a).cast<float>();

    float det = M.determinant();
    if (std::abs(det) < EPSILON) {
        weights[0] = weights[1] = weights[2] = weights[3] = 0.25;
        return false;
    }

    vec3f r = (point - a).cast<float>();
    vec3f uv = M.colPivHouseholderQr().solve(r);

    // weights
    real w0 = 1.0f - uv.x() - uv.y() - uv.z(); // a
    real w1 = uv.x();                          // b
    real w2 = uv.y();                          // c
    real w3 = uv.z();                          // d

    weights[0] = w0;
    weights[1] = w1;
    weights[2] = w2;
    weights[3] = w3;

    const real TOLERANCE = -1e-6f;
    bool isInside = (w0 >= TOLERANCE) && (w1 >= TOLERANCE) && (w2 >= TOLERANCE) && (w3 >= TOLERANCE);

    real sum = w0 + w1 + w2 + w3;
    if (std::abs(sum - 1.0f) > 1e-4f) {
        real invSum = 1.0f / sum;
        weights[0] *= invSum;
        weights[1] *= invSum;
        weights[2] *= invSum;
        weights[3] *= invSum;
    }

    return isInside;
}
BarycentricData FindContainingTetrahedron(
    const TetMesh& tetMesh, // tet mesh data 
    const vec3& point       // query point
) {
    BarycentricData result;
    int bestTetIndex = -1;
    vec4 bestWeights = vec4::Zero();
    real bestMinWeight = -1e9f;

    // for each all tet
    for (int i = 0; i < tetMesh.tetrahedrons.size(); ++i) {
        const int4& tet = tetMesh.tetrahedrons[i];
        std::vector<real> weights;

        if (TryBarycentricInTet(tetMesh, tet, point, weights)) {
            result.tetIndex = i;
            result.vertexIndices = tet;
            result.weights = vec4(weights[0], weights[1], weights[2], weights[3]);

            // make sure sum = 1.0
            real sum = result.weights.sum();
            if (std::abs(sum - 1.0f) > 1e-6f) {
                result.weights /= sum;
            }
            return result;
        }
        else {
            real currentMin = *std::min_element(weights.begin(), weights.end());
            if (currentMin > bestMinWeight) {
                bestMinWeight = currentMin;
                bestTetIndex = i;
                bestWeights = vec4(weights[0], weights[1], weights[2], weights[3]);
            }
        }
    }

    if (bestTetIndex >= 0) {
        vec4 clamped = bestWeights.cwiseMax(0.0f);
        real sum = clamped.sum();

        if (sum < 1e-8f) {
            clamped = vec4(0.25f, 0.25f, 0.25f, 0.25f);
        }
        else {
            clamped /= sum;
        }

        result.tetIndex = bestTetIndex;
        result.vertexIndices = tetMesh.tetrahedrons[bestTetIndex];
        result.weights = clamped;
        return result;
    }

    result.tetIndex = 0;
    result.vertexIndices = (tetMesh.tetrahedrons.empty() ? int4(0, 0, 0, 0) : tetMesh.tetrahedrons[0]);
    result.weights = vec4(0.25f, 0.25f, 0.25f, 0.25f);
    return result;
}