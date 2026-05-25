#include "sphere.h"

Sphere::Sphere() {
    Loader::LoadObj(sphere_mesh, "assets/models/other/sphere.obj");
    ObjRender::CreateBuffers(sphere_mesh, VAO, VBO, EBO);

    shader = new Shader("glsl/sphere.vert", "glsl/sphere.frag");
}

Sphere::~Sphere() {
    delete shader;
}

void Sphere::EnableDrawing() {
    enableDrawing = true;
}

void Sphere::DisableDrawing() {
    enableDrawing = false;
}

void Sphere::Draw(const vec3f& position, const float& scale, const vec3f& color, Camera& camera) {
    Draw({ DrawParams(position, scale, color) }, camera);
}

void Sphere::Draw(const std::vector<DrawParams>& spheres, Camera& camera) {
    if (!enableDrawing || spheres.empty()) return;

    shader->Bind();
    shader->SetMat4("view", camera.GetViewMatrix(), false);
    shader->SetMat4("projection", camera.GetProjectionMatrix(), false);
    glBindVertexArray(VAO);

    for (const auto& param : spheres) {
        mat4f model = Transform::Translate(param.position) * Transform::Scale(param.scale);

        shader->SetMat4("model", model, false);
        shader->SetVec3("color", param.color);

        for (const auto& subMesh : sphere_mesh.subMeshes) {
            glDrawElements(GL_TRIANGLES, subMesh.indexCount, GL_UNSIGNED_INT,
                (void*)(subMesh.startIndex * sizeof(int)));
        }
    }

    glBindVertexArray(0);
    shader->Unbind();
}