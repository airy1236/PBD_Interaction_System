#ifndef __CUTTING_PLANE_H__
#define __CUTTING_PLANE_H__

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include "../common/common.h"
#include "../simulator/ray_cast.hpp"
#include "camera.h"

class CuttingPlane {
    REFLECT_FRIEND
public:
    CuttingPlane() = default;
    ~CuttingPlane() { Destroy(); }

    void Initialize();

    void Render(Camera& camera);
    void Render(mat4f& view, mat4f& projection); // render for VR

    void Update(const Ray& mouse_ray, const Camera& camera, const float& plane_distance = 5.0f);

    void Destroy();

    void SetPlane(const Plane& plane) { plane_ = plane; }
    Plane GetPlane() { return plane_; }
    float GetPlaneSize() { return plane_size; }

    void SetVisible(bool visible) { is_visible_ = visible; }
    bool IsVisible() const { return is_visible_; }

private:
    GLuint vao_ = 0;
    GLuint vbo_ = 0;
    GLuint shader_program_ = 0;

    // plane
    Plane plane_;
    float plane_size = 4.0f;
    float angle_x = 0.0;
    float angle_y = 0.0;
    float angle_z = 120.0;
    vec4f color = vec4f(1.0, 0.713, 0.757, 1.0);
    mat4f model_matrix_ = mat4f::Identity();
    mat4f model_transform_ = mat4f::Identity();
    bool is_visible_ = false;

    // shader program
    void InitShaderProgram();
    // vertices
    void GeneratePlaneVertices();
};

REFLECT_BEGIN(CuttingPlane)
    REFLECT_FIELD(plane_size, Reflection::Meta::Range(2.0f, 8.0f))
    //REFLECT_FIELD(angle_x, Reflection::Meta::Range(0.0f, 180.0f))
    //REFLECT_FIELD(angle_y, Reflection::Meta::Range(0.0f, 180.0f))
    //REFLECT_FIELD(angle_z, Reflection::Meta::Range(0.0f, 240.0f))
    REFLECT_FIELD(color)
    REFLECT_FIELD(is_visible_, Reflection::Meta::ReadOnly())
REFLECT_END()

#endif