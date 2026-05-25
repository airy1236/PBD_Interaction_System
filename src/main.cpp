#include "common/common.h"
#include "common/transform.hpp"

#include "application/window.h"
#include "application/input.h"

#include "render/camera.h"
#include "render/mesh.h"
#include "render/shader.h"
#include "render/mesh_render.h"
#include "render/skybox.h"
#include "render/gui/editor.h"

#include "loader/loader.h"
#include "simulator/deformation.h"



// scene data object
SceneData scene_data;
void LoadSceneData() {
    Loader::LoadScene(scene_data, "assets/scenes/bunny.json"); // modify the path here to load different files
};


GLFWwindow* SetOpenGLAndWindow() {
    Window::GetInstance()->Initialize(WINDOW_WIDTH, WINDOW_HEIGHT);

    glViewport(0, 0, VIEWPORT_WIDTH, VIEWPORT_HEIGHT); GL_CHECK_ERROR();
    // msaa
    glEnable(GL_MULTISAMPLE);
    // depth test
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    // back face culling
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);

    return Window::GetInstance()->GetWindow();
}

Input SetInputMapping(GLFWwindow* window) {
    // init input
    Input input(window);
    input.BindKey(Camera::ACTION_MOVE_FORWARD, GLFW_KEY_W);
    input.BindKey(Camera::ACTION_MOVE_BACKWARD, GLFW_KEY_S);
    input.BindKey(Camera::ACTION_MOVE_LEFT, GLFW_KEY_A);
    input.BindKey(Camera::ACTION_MOVE_RIGHT, GLFW_KEY_D);
    input.BindKey(Camera::ACTION_MOVE_UP, GLFW_KEY_SPACE);
    input.BindKey(Camera::ACTION_MOVE_DOWN, GLFW_KEY_LEFT_SHIFT);

    return input;
}

int main(int argc, const char* argv[]) {
    LoadSceneData(); // load scene



    GLFWwindow* window = SetOpenGLAndWindow();
    
    Input input = SetInputMapping(window);

    Camera camera;
    camera.SetPerspective(Transform::Radians(45.0f), (float)VIEWPORT_WIDTH / VIEWPORT_HEIGHT, 0.1f, 100.0f);
    camera.SetLookAt(vec3f(0.0, 0.0, -5.0), vec3f(0.0, 0.0, 0.0));
    // rigister callback
    input.RegisterMousePosCallback([&camera](double xpos, double ypos) {
        camera.ProcessMouseMovement(xpos, ypos);
        });
    input.RegisterMouseButtonCallback([&camera](int button, int action, int mods) {
        camera.ProcessMouseButton(button, action, mods);
        });
    input.RegisterScrollCallback([&camera](double xoffset, double yoffset) {
        camera.ProcessMouseScroll(xoffset, yoffset);
        });

    // skybox
    Skybox skybox;
    skybox.Initialize("assets/skybox/hdr/01.hdr");


    // model matrix
    mat4f model = Transform::Rotate(90.0, vec3f(0.0, 1.0, 0.0));
    // mat4f model = mat4f::Identity();
    
    // load collision plane
    ObjMesh floor;
    Loader::LoadObj(floor, "assets/models/other/plane.obj");
    GLuint floor_vao, floor_vbo, floor_ebo;
    ObjRender::CreateBuffers(floor, floor_vao, floor_vbo, floor_ebo);
    Shader floor_shader("glsl/obj_normal.vert", "glsl/obj_normal.frag");
    mat4f m = Transform::Model(vec3f(0.0f, -3.0f, 0.0f), vec3f(Transform::Radians(90.0f), 0.0f, 0.0f), vec3f(5.0f, 5.0f, 1.0f));

    // load obj test
    ObjMesh obj_mesh;
    Loader::LoadObj(obj_mesh, scene_data.obj_path);
    GLuint obj_vao, obj_vbo, obj_ebo;
    ObjRender::CreateBuffers(obj_mesh, obj_vao, obj_vbo, obj_ebo);
    Shader obj_shader("glsl/obj_normal.vert", "glsl/obj_normal.frag");
    
    // load tet test
    TetMesh tet_mesh;
    // Loader::LoadTet(tet_mesh, "assets/models/bunny/bunny.tet");
    Loader::LoadTet(tet_mesh, scene_data.tet_path);
    GLuint tet_vao, tet_vbo, tet_ebo;
    TetRender::CreateWireframeBuffers(tet_mesh, tet_vao, tet_vbo, tet_ebo);
    Shader tet_shader("glsl/tet_wireframe.vert", "glsl/tet_wireframe.frag");

    // init simulator
    Deformation deformation = Deformation();
    deformation.Initialize(obj_mesh, tet_mesh, input, model, VIEWPORT_WIDTH, VIEWPORT_HEIGHT);

    GUI::Editor* editor = new GUI::Editor();
    editor->Initialize(window);

    GLuint viewport_FBO = 0;
    GLuint viewport_ColorAttachment = 0, viewport_DepthAttachment = 0;
    glGenFramebuffers(1, &viewport_FBO);
    glBindFramebuffer(GL_FRAMEBUFFER, viewport_FBO);

    glGenTextures(1, &viewport_ColorAttachment);
    glBindTexture(GL_TEXTURE_2D, viewport_ColorAttachment);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, VIEWPORT_WIDTH, VIEWPORT_HEIGHT, 0, GL_RGBA, GL_FLOAT, NULL);

    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR); // linear filter
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    // set anisotropy filter
    glGenerateMipmap(GL_TEXTURE_2D); // mipmap
    GLfloat maxAniso;
    glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY, &maxAniso);
    glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY, maxAniso);

    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, viewport_ColorAttachment, 0);
    glGenRenderbuffers(1, &viewport_DepthAttachment);
    glBindRenderbuffer(GL_RENDERBUFFER, viewport_DepthAttachment);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, VIEWPORT_WIDTH, VIEWPORT_HEIGHT);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, viewport_DepthAttachment);
    GLenum drawBuffers[] = { GL_COLOR_ATTACHMENT0 };
    glDrawBuffers(1, drawBuffers);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);


    // set parameters
    deformation.SetDeformationParameters(
        scene_data.gravity, 
        scene_data.time_step, 
        scene_data.damping_factor, 
        scene_data.iterations, 
        scene_data.stretch_stiffness, 
        scene_data.volume_stiffness, 
        scene_data.energy_stiffness
    );
    deformation.SetCollisionParameters(
        scene_data.bound_size,
        scene_data.rebound_coefficient,
        scene_data.collision_radius,
        scene_data.is_friction,
        scene_data.static_friction_coeffiecient,
        scene_data.dynamic_friction_coeffient,
        scene_data.ground_friction_intensity
    );

    auto lastTime = std::chrono::high_resolution_clock::now();
    while (Window::GetInstance()->Update()) {
        // LOG_START_TIMER();

        // compute deltaTime
        auto currentTime = std::chrono::high_resolution_clock::now();
        float deltaTime = std::chrono::duration<float>(currentTime - lastTime).count();
        lastTime = currentTime;

        camera.ProcessInput(input, deltaTime);

        glBindFramebuffer(GL_FRAMEBUFFER, viewport_FBO);
        glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        // render skybox
        skybox.Render(camera.GetViewMatrix(), camera.GetProjectionMatrix());


        deformation.Update(obj_mesh, tet_mesh, model, input, camera);
        ObjRender::UpdateVertexBuffer(obj_mesh, obj_vbo, obj_ebo);
        TetRender::UpdateVertexBuffer(tet_mesh, tet_vbo, tet_ebo);


        obj_shader.Bind();
        obj_shader.SetMat4("model", model, false);
        obj_shader.SetMat4("view", camera.GetViewMatrix(), false);
        obj_shader.SetMat4("projection", camera.GetProjectionMatrix(), false);
        glBindVertexArray(obj_vao);
        for (const auto& subMesh : obj_mesh.subMeshes) {
            glDrawElements(GL_TRIANGLES, subMesh.indexCount, GL_UNSIGNED_INT,
                (void*)(subMesh.startIndex * sizeof(int)));
        }
        glBindVertexArray(0);
        obj_shader.Unbind();

        tet_shader.Bind();
        tet_shader.SetMat4("model", model, false);
        tet_shader.SetMat4("view", camera.GetViewMatrix(), false);
        tet_shader.SetMat4("projection", camera.GetProjectionMatrix(), false);
        tet_shader.SetVec4("color", vec4f(1.0, 1.0, 1.0, 1.0));
        glBindVertexArray(tet_vao);
        glDrawElements(GL_LINES, tet_mesh.edges.size() * 2, GL_UNSIGNED_INT, 0);
        glBindVertexArray(0);
        tet_shader.Unbind();

        floor_shader.Bind();
        floor_shader.SetMat4("model", m, false);
        floor_shader.SetMat4("view", camera.GetViewMatrix(), false);
        floor_shader.SetMat4("projection", camera.GetProjectionMatrix(), false);
        glBindVertexArray(floor_vao);
        glDrawElements(GL_TRIANGLES, 6, GL_UNSIGNED_INT, 0);
        glBindVertexArray(0);
        floor_shader.Unbind();

        glBindFramebuffer(GL_FRAMEBUFFER, 0);

        editor->Draw(viewport_ColorAttachment, obj_mesh, tet_mesh, deformation, camera);

        // LOG_END_TIMER();
    }

    skybox.Destroy();

    deformation.Destroy();

    editor->Destroy();

    Window::GetInstance()->Destroy();


	return 0;
}