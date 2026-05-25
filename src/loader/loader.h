#ifndef __LODADER_H__
#define __LODADER_H__

#include <unordered_map>

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include "tiny_obj_loader/tiny_obj_loader.h"

#include "../common/common.h"
#include "../render/mesh.h"

class Loader {
public:
    // load scene file (json)
    static bool LoadScene(SceneData& scene, const std::string& path);

    // load obj model file to ObjMesh
    static bool LoadObj(ObjMesh& mesh, const std::string& objPath, const std::string& mtlBasePath = "");


    // load tet file data to TetMesh
    static bool LoadTet(TetMesh& mesh, const std::string& filePath);

private:

    // v/vt/vn buffer
    struct VertexKey {
        int v_idx, vt_idx, vn_idx;

        bool operator==(const VertexKey& other) const {
            return v_idx == other.v_idx && vt_idx == other.vt_idx && vn_idx == other.vn_idx;
        }
    };

    // vertex hash index
    struct VertexKeyHash {
        size_t operator()(const VertexKey& key) const {
            size_t h1 = std::hash<int>()(key.v_idx);
            size_t h2 = std::hash<int>()(key.vt_idx);
            size_t h3 = std::hash<int>()(key.vn_idx);
            return h1 ^ (h2 << 1) ^ (h3 << 2);
        }
    };

    // parse obj model file
    static void ParseShapes(ObjMesh& mesh,
        const tinyobj::attrib_t& attrib,
        const std::vector<tinyobj::shape_t>& shapes,
        const std::vector<tinyobj::material_t>& materials);





    // load tet data from string
    static bool LoadFromString(TetMesh& mesh, const std::string& data);

    static void ParseVertex(const std::vector<std::string>& parts, TetMesh& mesh);

    static void ParseTetrahedron(const std::vector<std::string>& parts, TetMesh& mesh);

    static std::vector<std::string> SplitString(const std::string& s, char delimiter);

    static std::string Trim(const std::string& str);

};


#endif