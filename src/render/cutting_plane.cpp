#include "cutting_plane.h"

static const char* vertex_shader_source = R"(
#version 460 core
layout (location = 0) in vec3 aPos;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

void main() {
    gl_Position = projection * view * model * vec4(aPos, 1.0);
}
)";

static const char* fragment_shader_source = R"(
#version 460 core
out vec4 FragColor;

uniform vec4 color;

void main() {
    FragColor = color;
}
)";

void CuttingPlane::Initialize() {
    is_visible_ = true;

    InitShaderProgram();

    GeneratePlaneVertices();

    model_transform_ = 
        Transform::RotateZ(Transform::Radians(angle_z)) * 
        Transform::RotateY(Transform::Radians(angle_y)) * 
        Transform::RotateX(Transform::Radians(angle_x));
    model_matrix_ = Transform::Translate(vec3f(-2.0, 0.0, 0.0)) * model_transform_;

    // create a plane to calculation
    plane_ = Plane();
}

void CuttingPlane::Render(Camera& camera) {
    if (!is_visible_ || vao_ == 0 || shader_program_ == 0) return;

    glDisable(GL_CULL_FACE);

    glUseProgram(shader_program_);

    mat4f view = camera.GetViewMatrix();
    mat4f projection = camera.GetProjectionMatrix();
    GLint model_loc = glGetUniformLocation(shader_program_, "model");
    GLint view_loc = glGetUniformLocation(shader_program_, "view");
    GLint proj_loc = glGetUniformLocation(shader_program_, "projection");
    GLint color_loc = glGetUniformLocation(shader_program_, "color");
    glUniformMatrix4fv(model_loc, 1, GL_FALSE, model_matrix_.data());
    glUniformMatrix4fv(view_loc, 1, GL_FALSE, view.data());
    glUniformMatrix4fv(proj_loc, 1, GL_FALSE, projection.data());
    glUniform4f(color_loc, color[0], color[1], color[2], color[3]);
    glBindVertexArray(vao_);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glBindVertexArray(0);

    glEnable(GL_CULL_FACE);
}

void CuttingPlane::Render(mat4f& view, mat4f& projection) {
    if (!is_visible_ || vao_ == 0 || shader_program_ == 0) return;

    glDisable(GL_CULL_FACE);

    glUseProgram(shader_program_);

    GLint model_loc = glGetUniformLocation(shader_program_, "model");
    GLint view_loc = glGetUniformLocation(shader_program_, "view");
    GLint proj_loc = glGetUniformLocation(shader_program_, "projection");
    GLint color_loc = glGetUniformLocation(shader_program_, "color");
    glUniformMatrix4fv(model_loc, 1, GL_FALSE, model_matrix_.data());
    glUniformMatrix4fv(view_loc, 1, GL_FALSE, view.data());
    glUniformMatrix4fv(proj_loc, 1, GL_FALSE, projection.data());
    glUniform4f(color_loc, color[0], color[1], color[2], color[3]);
    glBindVertexArray(vao_);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glBindVertexArray(0);

    glEnable(GL_CULL_FACE);
}

void CuttingPlane::Update(const Ray& mouse_ray, const Camera& camera, const float& plane_distance) {
    if (!is_visible_) return;

    vec3f camera_pos = camera.GetPosition();
    vec3f ray_dir = vec3f(mouse_ray.direction.x(), mouse_ray.direction.y(), mouse_ray.direction.z());

    vec3f target_point = camera_pos + ray_dir * plane_distance;

    // update model matrix 
    model_transform_ = 
        Transform::RotateZ(Transform::Radians(angle_z)) * 
        Transform::RotateY(Transform::Radians(angle_y)) * 
        Transform::RotateX(Transform::Radians(angle_x));
    model_matrix_ = mat4f::Identity();
    model_matrix_.block<3, 1>(0, 3) = target_point; // translate to target position
    model_matrix_ = model_matrix_ * model_transform_;

    // update plane transform
    vec4f plane_normal = model_matrix_ * vec4f(0.0, -1.0, 0.0, 0.0);
    plane_ = Plane(plane_normal.head<3>().cast<real>(), target_point.cast<real>());

}

void CuttingPlane::Destroy() {
    if (vbo_ != 0) glDeleteBuffers(1, &vbo_);
    if (vao_ != 0) glDeleteVertexArrays(1, &vao_);
    if (shader_program_ != 0) glDeleteProgram(shader_program_);

    vao_ = 0;
    vbo_ = 0;
    shader_program_ = 0;
    is_visible_ = false;

}

void CuttingPlane::InitShaderProgram() {
    GLuint vertex_shader = glCreateShader(GL_VERTEX_SHADER);
    glShaderSource(vertex_shader, 1, &vertex_shader_source, nullptr);
    glCompileShader(vertex_shader);

    int success;
    char info_log[512];
    glGetShaderiv(vertex_shader, GL_COMPILE_STATUS, &success);
    if (!success) {
        glGetShaderInfoLog(vertex_shader, 512, nullptr, info_log);
        std::cerr << "Vertex shader compile error: " << info_log << std::endl;
    }

    GLuint fragment_shader = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(fragment_shader, 1, &fragment_shader_source, nullptr);
    glCompileShader(fragment_shader);

    glGetShaderiv(fragment_shader, GL_COMPILE_STATUS, &success);
    if (!success) {
        glGetShaderInfoLog(fragment_shader, 512, nullptr, info_log);
        std::cerr << "Fragment shader compile error: " << info_log << std::endl;
    }

    shader_program_ = glCreateProgram();
    glAttachShader(shader_program_, vertex_shader);
    glAttachShader(shader_program_, fragment_shader);
    glLinkProgram(shader_program_);

    glGetProgramiv(shader_program_, GL_LINK_STATUS, &success);
    if (!success) {
        glGetProgramInfoLog(shader_program_, 512, nullptr, info_log);
        std::cerr << "Shader program link error: " << info_log << std::endl;
    }

    glDeleteShader(vertex_shader);
    glDeleteShader(fragment_shader);
}

void CuttingPlane::GeneratePlaneVertices() {
    const float half_size = plane_size * 0.5f;
    const float vertices[] = {
        -half_size,  0.0f, -half_size,
         half_size,  0.0f, -half_size,
        -half_size,  0.0f,  half_size,
         half_size,  0.0f,  half_size
    };

    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &vbo_);

    glBindVertexArray(vao_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);
}