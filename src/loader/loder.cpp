#include "loader.h"

#include <cctype>
#include <fstream>

#define TINYOBJLOADER_IMPLEMENTATION
#include "tiny_obj_loader/tiny_obj_loader.h"
#include <nlohmann/json.hpp>

#include "../render/mesh_render.h"

using json = nlohmann::json;
bool Loader::LoadScene(SceneData& scene, const std::string& path) {
    try {
        std::ifstream json_file(path);
        if (!json_file.is_open()) {
            LOG_ERROR("Fail to open the scene file: %s", path);
        }

        json json_data;
        json_file >> json_data;
        json_file.close();

        if (json_data.contains("mesh_file_path")) {
            auto& mesh_path_node = json_data["mesh_file_path"];
            scene.obj_path = mesh_path_node.value("obj_path", scene.obj_path);
            scene.tet_path = mesh_path_node.value("tet_path", scene.tet_path);
        }

        if (json_data.contains("deformation_parameters")) {
            auto& deform_node = json_data["deformation_parameters"];

            if (deform_node.contains("gravity")) {
                auto& gravity_node = deform_node["gravity"];
                scene.gravity.x() = gravity_node.value("x", 0.0f);
                scene.gravity.y() = gravity_node.value("y", 0.0f);
                scene.gravity.z() = gravity_node.value("z", 0.0f);
            }

            scene.time_step = deform_node.value("time_step", scene.time_step);
            scene.damping_factor = deform_node.value("damping_factor", scene.damping_factor);
            scene.iterations = deform_node.value("iterations", scene.iterations);
            scene.stretch_stiffness = deform_node.value("stretch_stiffness", scene.stretch_stiffness);
            scene.volume_stiffness = deform_node.value("volume_stiffness", scene.volume_stiffness);
            scene.energy_stiffness = deform_node.value("energy_stiffness", scene.energy_stiffness);
        }

        if (json_data.contains("collision_parameters")) {
            auto& collision_node = json_data["collision_parameters"];

            scene.bound_size = collision_node.value("bound_size", scene.bound_size);
            scene.rebound_coefficient = collision_node.value("rebound_coefficient", scene.rebound_coefficient);
            scene.collision_radius = collision_node.value("collision_radius", scene.collision_radius);

            bool is_friction_bool = collision_node.value("is_friction", true);
            scene.is_friction = is_friction_bool ? 1.0f : 0.0f;

            scene.static_friction_coeffiecient = collision_node.value("static_friction_coeffiecient", scene.static_friction_coeffiecient);
            scene.dynamic_friction_coeffient = collision_node.value("dynamic_friction_coeffient", scene.dynamic_friction_coeffient);
            scene.ground_friction_intensity = collision_node.value("ground_friction_intensity", scene.ground_friction_intensity);
        }

        LOG_SUCCESS("The scene file loaded successfully!");
        return true;
    }
    catch (const std::exception& e) {
        LOG_ERROR("Fail to load the scene file: %s", e.what());
        return false;
    }

}

bool Loader::LoadObj(ObjMesh& mesh, const std::string& objPath, const std::string& mtlBasePath) {
    // mesh.Clear();

    tinyobj::attrib_t attrib;                   // onrignal data(vertex, normal, uv...)
    std::vector<tinyobj::shape_t> shapes;       // 1 shape <-> 1 submesh
    std::vector<tinyobj::material_t> materials; // material list
    std::string warn, err;

    tinyobj::MaterialReader* matReader = nullptr;
    std::unique_ptr<tinyobj::MaterialReader> matReaderPtr;
    bool loadMaterials = !mtlBasePath.empty();

    if (loadMaterials) {
        try {
            matReaderPtr = std::make_unique<tinyobj::MaterialFileReader>(mtlBasePath);
            matReader = matReaderPtr.get();
            LOG_INFO("[Loader] Try to load materials from: %s", mtlBasePath);
        }
        catch (const std::exception& e) {
            LOG_WARNING("[Loader] Warning: Create MaterialReader failed - %s", e.what());
            loadMaterials = false; // fail to create material 
            matReader = nullptr;
        }
    }

    bool loadSuccess = tinyobj::LoadObj(&attrib, &shapes, &materials, &warn, &err, objPath.c_str());

    if (!warn.empty()) {
        if (warn.find("material") != std::string::npos && !loadMaterials) {
            LOG_WARNING("[Loader] Warning (ignore if no material needed): %s", warn.c_str());
        }
        else {
            LOG_WARNING("[Loader] Warning: %s", warn.c_str());
        }
    }

    if (!err.empty()) {
        if (err.find("material") != std::string::npos && !loadMaterials) {
            LOG_WARNING("[Loader] Warning (ignore if no material needed): %s", err.c_str());
        }
        else {
            LOG_WARNING("[Loader] Fatal Error: %s", err.c_str());
            return false;
        }
    }

    if (!loadSuccess) {
        LOG_WARNING("[Loader] Load OBJ failed: %s", objPath);
        return false;
    }

    // parse model data
    ParseShapes(mesh, attrib, shapes, materials);

    if (mesh.normals.empty() && !mesh.vertices.empty() && !mesh.triangles.empty()) {
        try {
            mesh.RecalculateNormals();
        }
        catch (const std::runtime_error& e) {
            LOG_ERROR("[Loader] RecalculateNormals failed: %s", e.what());
        }
    }

    if (!mesh.uv.empty() && !mesh.normals.empty() && !mesh.triangles.empty()) {
        try {
            mesh.RecalculateTangents();
        }
        catch (const std::runtime_error& e) {
            LOG_ERROR("[Loader] RecalculateTangents failed: %s", e.what());
        }
    }

    if (!mesh.IsValid()) {
        LOG_ERROR("[Loader] Loaded mesh is INVALID!");
        return false;
    }


    LOG_SUCCESS("[Loader] Load success : %s", objPath.c_str());
    LOG_SUCCESS("[Loader] Material loading: %s", (loadMaterials ? "Enabled" : "Disabled"));

#ifdef DEBUG_MODE
    mesh.PrintInfo();
#endif

    return true;
}

void Loader::ParseShapes(ObjMesh& mesh,
    const tinyobj::attrib_t& attrib,
    const std::vector<tinyobj::shape_t>& shapes,
    const std::vector<tinyobj::material_t>& materials) {

    std::unordered_map<VertexKey, int, VertexKeyHash> vertexMap;
    std::vector<vec3> vertices;
    std::vector<vec2> uvs;
    std::vector<vec3> normals;

    int currentVertexId = 0;
    int currentSubMeshIndex = 0;

    for (const auto& shape : shapes) {
        const auto& meshData = shape.mesh;
        if (meshData.num_face_vertices.empty()) continue;

        std::vector<int> subMeshTriangles;

        for (size_t f = 0; f < meshData.num_face_vertices.size(); f++) {
            int faceVertexCount = meshData.num_face_vertices[f];
            if (faceVertexCount != 3) {
                LOG_WARNING("[Loader] Skip non-triangle face (vertex count: %d)", faceVertexCount);
                continue;
            }

            for (size_t v = 0; v < faceVertexCount; v++) {
                const tinyobj::index_t& idx = meshData.indices[f * 3 + v];

                VertexKey key;
                key.v_idx = idx.vertex_index;
                if (key.v_idx < 0) key.v_idx += static_cast<int>(attrib.vertices.size() / 3);
                key.vt_idx = idx.texcoord_index;
                if (key.vt_idx < 0) key.vt_idx += static_cast<int>(attrib.texcoords.size() / 2);
                key.vn_idx = idx.normal_index;
                if (key.vn_idx < 0) key.vn_idx += static_cast<int>(attrib.normals.size() / 3);

                if (vertexMap.find(key) == vertexMap.end()) {
                    vec3 pos;
                    pos.x() = attrib.vertices[3 * key.v_idx + 0];
                    pos.y() = attrib.vertices[3 * key.v_idx + 1];
                    pos.z() = attrib.vertices[3 * key.v_idx + 2];
                    vertices.push_back(pos);

                    vec2 uv;
                    if (key.vt_idx >= 0 && key.vt_idx < static_cast<int>(attrib.texcoords.size() / 2)) {
                        uv.x() = attrib.texcoords[2 * key.vt_idx + 0];
                        uv.y() = 1.0f - attrib.texcoords[2 * key.vt_idx + 1];
                    }
                    else {
                        uv = vec2(0.0f, 0.0f);
                    }
                    uvs.push_back(uv);

                    vec3 normal;
                    if (key.vn_idx >= 0 && key.vn_idx < static_cast<int>(attrib.normals.size() / 3)) {
                        normal.x() = attrib.normals[3 * key.vn_idx + 0];
                        normal.y() = attrib.normals[3 * key.vn_idx + 1];
                        normal.z() = attrib.normals[3 * key.vn_idx + 2];
                    }
                    else {
                        normal = vec3(0.0f, 0.0f, 0.0f);
                    }
                    normals.push_back(normal);

                    vertexMap[key] = currentVertexId++;
                }

                subMeshTriangles.push_back(vertexMap[key]);
            }
        }

        mesh.SetVertices(vertices);
        mesh.SetTriangles(subMeshTriangles, currentSubMeshIndex);

        if (currentSubMeshIndex < static_cast<int>(mesh.subMeshes.size())) {
            int matIdx = meshData.material_ids.empty() ? 0 : meshData.material_ids[0];
            mesh.subMeshes[currentSubMeshIndex].materialIndex = matIdx;
        }
        currentSubMeshIndex++;
    }


    if (!uvs.empty()) {
        try {
            mesh.SetUVs(0, uvs);
        }
        catch (const std::invalid_argument& e) {
            LOG_ERROR("[Loader] SetUVs failed: %s", e.what());
        }
    }
    if (!normals.empty()) {
        try {
            mesh.SetNormals(normals);
        }
        catch (const std::invalid_argument& e) {
            LOG_ERROR("[Loader] SetNormals failed: %s", e.what());
        }
    }
}



bool Loader::LoadTet(TetMesh& mesh, const std::string& filePath) {
    std::ifstream file(filePath);
    if (!file.is_open()) {
        LOG_ERROR("[Loader] Failed to open file: %s", filePath.c_str());
        return false;
    }

    std::stringstream buffer;
    buffer << file.rdbuf();
    file.close();

    std::string data = buffer.str();
    return LoadFromString(mesh, data);
}

bool Loader::LoadFromString(TetMesh& mesh, const std::string& data) {
    mesh.positions.clear();
    mesh.tetrahedrons.clear();
    mesh.edges.clear();
    mesh.triangle.clear();
    mesh.Normals.clear();
    mesh.center.clear();
    mesh.centerDistances.clear();
    mesh.prePositions.clear();
    mesh.velocities.clear();
    mesh.forces.clear();
    mesh.volumes.clear();
    mesh.distances.clear();

    // set mass
    mesh.mass = 5.0f;
    mesh.invMass = 1.0f / mesh.mass;

    std::istringstream stream(data);
    std::string line;
    int lineNum = 0;

    while (std::getline(stream, line)) {
        lineNum++;

        line = Trim(line);
        if (line.empty() || line[0] == '#' || line.substr(0, 3) == "###") {
            continue;
        }

        auto parts = SplitString(line, ' ');
        if (parts.empty()) continue;

        if (parts[0] == "v") {
            ParseVertex(parts, mesh);
        }
        else if (parts[0] == "t") {
            ParseTetrahedron(parts, mesh);
        }
        else if (parts[0] == "l") { // skip 
        }
        else {
            LOG_WARNING("[Loader] Unknown line type at line %d: %s", lineNum, parts[0].c_str());
        }
    }

    if (mesh.positions.empty()) {
        LOG_ERROR("[Loader] No vertices loaded");
        return false;
    }

    if (mesh.tetrahedrons.empty()) {
        LOG_ERROR("[Loader] No tetrahedrons loaded");
        return false;
    }

    // generate topology
    TetRender::GenerateTopology(mesh);

    // compute tet adjacency
    //LOG_START_TIMER();
    TetRender::ComputeTetAdjacency(mesh);
    //LOG_END_TIMER();

    // compute tet properties
    TetRender::ComputeTetProperties(mesh);

    // initialize physics properties
    TetRender::InitializePhysicsProperties(mesh);

    LOG_SUCCESS("[Loader] Loaded successfully");
    LOG_INFO("[Loader] Vertices: %d", mesh.positions.size());
    LOG_INFO("[Loader] Tetrahedrons: %d", mesh.tetrahedrons.size());
    LOG_INFO("[Loader] Edges: %d", mesh.edges.size());
    LOG_INFO("[Loader] Triangles: %d", mesh.triangle.size());

    return true;
}

void Loader::ParseVertex(const std::vector<std::string>& parts, TetMesh& mesh) {
    if (parts.size() < 4) {
        LOG_WARNING("[Loader] Invalid vertex line: not enough parameters");
        return;
    }

    try {
#ifdef USE_DOUBLE
        real x = std::stod(parts[1]);
        real y = std::stod(parts[2]);
        real z = std::stod(parts[3]);
#else
        real x = std::stof(parts[1]);
        real y = std::stof(parts[2]);
        real z = std::stof(parts[3]);
#endif

        // x = -x;

        mesh.positions.push_back(vec3(x, y, z));
    }
    catch (const std::exception& e) {
        LOG_WARNING("[Loader] Failed to parse vertex: %s", e.what());
    }
}

void Loader::ParseTetrahedron(const std::vector<std::string>& parts, TetMesh& mesh) {
    if (parts.size() < 5) {
        LOG_WARNING("[Loader] Invalid tetrahedron line: not enough parameters");
        return;
    }

    try {
        int indices[4];
        for (int i = 0; i < 4; ++i) {
            indices[i] = std::stoi(parts[i + 1]);
        }

        mesh.tetrahedrons.push_back(int4(indices[0], indices[1], indices[2], indices[3]));
    }
    catch (const std::exception& e) {
        LOG_WARNING("[Loader] Failed to parse tetrahedron: %s", e.what());
    }
}

std::vector<std::string> Loader::SplitString(const std::string& s, char delimiter) {
    std::vector<std::string> tokens;
    std::string token;
    std::istringstream tokenStream(s);

    while (std::getline(tokenStream, token, delimiter)) {
        token = Trim(token);
        if (!token.empty()) {
            tokens.push_back(token);
        }
    }

    return tokens;
}

std::string Loader::Trim(const std::string& str) {
    size_t first = str.find_first_not_of(" \t\n\r");
    if (first == std::string::npos) {
        return "";
    }

    size_t last = str.find_last_not_of(" \t\n\r");
    return str.substr(first, last - first + 1);
}