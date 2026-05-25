#ifndef __SPHERE_H__
#define __SPHERE_H__

#include "../common/common.h"
#include "../common/transform.hpp"
#include "../loader/loader.h"
#include "camera.h"
#include "shader.h"
#include "mesh.h"
#include "mesh_render.h"

// for intersection point debug
class Sphere {
public:
    struct DrawParams {
        vec3f position;
        float scale;
        vec3f color;
        DrawParams(const vec3f& pos, float s, const vec3f& c)
            : position(pos), scale(s), color(c) {
        }
    };

    Sphere();
    ~Sphere();

    void EnableDrawing();
    void DisableDrawing();

    void Draw(const vec3f& position, const float& scale, const vec3f& color, Camera& camera); // single
    void Draw(const std::vector<DrawParams>& spheres, Camera& camera);                        // multi

private:
    Shader* shader = nullptr;
    ObjMesh sphere_mesh;

    GLuint VAO, VBO, EBO;

    bool enableDrawing = true;

};

#endif