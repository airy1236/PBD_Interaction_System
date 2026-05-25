#ifndef __MESH_RENDER_H__
#define __MESH_RENDER_H__

#include "../common/common.h"
#include "mesh.h"

class ObjRender {
public:

	// create VAO/VBO/EBO for OpenGL rendering
	static void CreateBuffers(const ObjMesh& mesh, GLuint& vao, GLuint& vbo, GLuint& ebo);

	// update vbo
	static void UpdateVertexBuffer(ObjMesh& mesh, GLuint& vbo, GLuint& ebo);

};

class TetRender {
public:

	static void CreatePointBuffers(const TetMesh& mesh, GLuint& vao, GLuint& vbo);

	static void CreateWireframeBuffers(const TetMesh& mesh, GLuint& vao, GLuint& vbo, GLuint& ebo);

	static void UpdateVertexBuffer(const TetMesh& mesh, GLuint& vbo, GLuint& ebo); // only for point or wireframe

	static void GenerateTopology(TetMesh& mesh);

    static void ComputeTetAdjacency(TetMesh& mesh);

	static void ComputeTetProperties(TetMesh& mesh);

	static void InitializePhysicsProperties(TetMesh& mesh);

private:

    struct VertexKey {
        int v_idx;

        bool operator==(const VertexKey& other) const {
            return v_idx == other.v_idx;
        }
    };

    struct VertexKeyHash {
        size_t operator()(const VertexKey& key) const {
            return std::hash<int>()(key.v_idx);
        }
    };

    struct EdgeKey {
        int v0_idx, v1_idx;

        bool operator==(const EdgeKey& other) const {
            // (a,b) == (b,a)
            return (v0_idx == other.v0_idx && v1_idx == other.v1_idx) ||
                (v0_idx == other.v1_idx && v1_idx == other.v0_idx);
        }
    };

    struct EdgeKeyHash {
        size_t operator()(const EdgeKey& key) const {
            int min_idx = std::min(key.v0_idx, key.v1_idx);
            int max_idx = std::max(key.v0_idx, key.v1_idx);
            size_t h1 = std::hash<int>()(min_idx);
            size_t h2 = std::hash<int>()(max_idx);
            return h1 ^ (h2 << 1);
        }
    };

    struct TriangleKey {
        int v0_idx, v1_idx, v2_idx;

        bool operator==(const TriangleKey& other) const {
            int this_arr[3] = { v0_idx, v1_idx, v2_idx };
            int other_arr[3] = { other.v0_idx, other.v1_idx, other.v2_idx };
            std::sort(this_arr, this_arr + 3);
            std::sort(other_arr, other_arr + 3);
            return this_arr[0] == other_arr[0] &&
                this_arr[1] == other_arr[1] &&
                this_arr[2] == other_arr[2];
        }
    };

    struct TriangleKeyHash {
        size_t operator()(const TriangleKey& key) const {
            int arr[3] = { key.v0_idx, key.v1_idx, key.v2_idx };
            std::sort(arr, arr + 3);
            size_t h1 = std::hash<int>()(arr[0]);
            size_t h2 = std::hash<int>()(arr[1]);
            size_t h3 = std::hash<int>()(arr[2]);
            return h1 ^ (h2 << 1) ^ (h3 << 2);
        }
    };

};

#endif