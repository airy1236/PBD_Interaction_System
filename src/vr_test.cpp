#include <unordered_map>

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
#include "render/gui/vr_ui_panel.h"
#include "render/render_queue.h"
#include "loader/loader.h"
#include "simulator/deformation.h"

// open DEBUG window
#define USE_DEBUG_WINDOW

// scene data object
SceneData scene_data;
Skybox skybox;
void LoadSceneData() {
    Loader::LoadScene(scene_data, "assets/scenes/bunny.json"); // modify the path here to load different files
    skybox.Initialize("assets/skybox/hdr/03.hdr");             // skybox file
};








// constant
// VR rendering resolution
const uint32_t RENDER_WIDTH = 2560;
const uint32_t RENDER_HEIGHT = 1440;
// desktop window size
const int WIDTH = 2560;
const int HEIGHT = 1440;

// global VR/OpenGL handle
vr::IVRSystem* g_pHMD = nullptr;               // VR device handle
vr::IVRCompositor* g_pCompositor = nullptr;    // VR compositor (submit to VR)
GLuint g_VRTextureLeft, g_VRTextureRight;      // left/right eye render texture
GLuint g_DepthBufferLeft, g_DepthBufferRight;  // left/right eye depth buffer object
GLuint g_FBOLeft, g_FBORight;                  // left/right eye frame buffer object





// controller position sphere resource
GLuint g_sphereVAO = 0, g_sphereVBO = 0, g_sphereEBO = 0;
GLuint g_sphereShader = 0;
int g_sphereIndexCount = 0;
Eigen::Vector3f g_leftSphereColor = Eigen::Vector3f(0.2f, 0.8f, 1.0f);  // cyan
Eigen::Vector3f g_rightSphereColor = Eigen::Vector3f(1.0f, 0.2f, 0.2f); // red

// generate unit sphere (radius = 1.0, subdivision level stacks/slices)
void GenerateSphereMesh(std::vector<float>& vertices, std::vector<unsigned int>& indices, float radius = 0.05f, int stacks = 16, int slices = 16) {
    vertices.clear();
    indices.clear();

    for (int i = 0; i <= stacks; ++i) {
        float v = (float)i / stacks;  // v range [0,1]
        float phi = v * PI;           // phi range [0, pi]

        for (int j = 0; j <= slices; ++j) {
            float u = (float)j / slices; // u range [0,1]
            float theta = u * 2.0f * PI; // theta range [0, 2pi]

            float x = radius * sin(phi) * cos(theta);
            float y = radius * sin(phi) * sin(theta);
            float z = radius * cos(phi);

            vertices.push_back(x);
            vertices.push_back(y);
            vertices.push_back(z);
        }
    }

    // generate triangle indices
    for (int i = 0; i < stacks; ++i) {
        for (int j = 0; j < slices; ++j) {
            int first = i * (slices + 1) + j;
            int second = first + slices + 1;

            indices.push_back(first);
            indices.push_back(second);
            indices.push_back(first + 1);

            indices.push_back(second);
            indices.push_back(second + 1);
            indices.push_back(first + 1);
        }
    }
}

// init sphere VAO/VBO/shaders
void InitSphereRenderer() {
    // genreate vertices and indices
    std::vector<float> vertices;
    std::vector<unsigned int> indices;
    GenerateSphereMesh(vertices, indices, 0.05f, 16, 16);
    g_sphereIndexCount = (int)indices.size();

    // create OpenGL buffer objects
    glGenVertexArrays(1, &g_sphereVAO);
    glGenBuffers(1, &g_sphereVBO);
    glGenBuffers(1, &g_sphereEBO);

    glBindVertexArray(g_sphereVAO);

    glBindBuffer(GL_ARRAY_BUFFER, g_sphereVBO);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g_sphereEBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.size() * sizeof(unsigned int), indices.data(), GL_STATIC_DRAW);

    // location = 0
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);

    glBindVertexArray(0);

    // shaders
    const char* vertSrc = R"(
        #version 460 core
        layout(location = 0) in vec3 aPos;
        uniform mat4 model;
        uniform mat4 view;
        uniform mat4 projection;
        void main() {
            gl_Position = projection * view * model * vec4(aPos, 1.0);
        }
    )";
    const char* fragSrc = R"(
        #version 460 core
        out vec4 FragColor;
        uniform vec3 color;
        void main() {
            FragColor = vec4(color, 1.0);
        }
    )";

    auto compileShader = [](GLenum type, const char* src) -> GLuint {
        GLuint shader = glCreateShader(type);
        glShaderSource(shader, 1, &src, nullptr);
        glCompileShader(shader);
        int success;
        glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
        if (!success) {
            char log[512];
            glGetShaderInfoLog(shader, 512, nullptr, log);
            LOG_ERROR("Shader compile error :", log);
        }
        return shader;
        };

    GLuint vs = compileShader(GL_VERTEX_SHADER, vertSrc);
    GLuint fs = compileShader(GL_FRAGMENT_SHADER, fragSrc);
    g_sphereShader = glCreateProgram();
    glAttachShader(g_sphereShader, vs);
    glAttachShader(g_sphereShader, fs);
    glLinkProgram(g_sphereShader);
    int success;
    glGetProgramiv(g_sphereShader, GL_LINK_STATUS, &success);
    if (!success) {
        char log[512];
        glGetProgramInfoLog(g_sphereShader, 512, nullptr, log);
        LOG_ERROR("Program link error: ", log);
    }
    glDeleteShader(vs);
    glDeleteShader(fs);
}
void RenderHandSpheres(const Input& input, const Eigen::Matrix4f& view, const Eigen::Matrix4f& proj, const Eigen::Matrix4f& offset) {
    if (!g_sphereVAO || !g_sphereShader) return;

    Eigen::Vector3f leftPosRaw, rightPosRaw;
    bool hasLeft = input.GetLeftHandWorldPos(leftPosRaw);
    bool hasRight = input.GetRightHandWorldPos(rightPosRaw);

    Eigen::Vector3f leftPos = (offset * Eigen::Vector4f(leftPosRaw.x(), leftPosRaw.y(), leftPosRaw.z(), 1.0f)).head<3>();
    Eigen::Vector3f rightPos = (offset * Eigen::Vector4f(rightPosRaw.x(), rightPosRaw.y(), rightPosRaw.z(), 1.0f)).head<3>();

    glUseProgram(g_sphereShader);
    glUniformMatrix4fv(glGetUniformLocation(g_sphereShader, "view"), 1, GL_FALSE, view.data());
    glUniformMatrix4fv(glGetUniformLocation(g_sphereShader, "projection"), 1, GL_FALSE, proj.data());
    

    glBindVertexArray(g_sphereVAO);

    // model matrix translation + scale
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();

    if (hasRight) {
        model.block<3, 1>(0, 3) = rightPos;
        glUniform3fv(glGetUniformLocation(g_sphereShader, "color"), 1, g_leftSphereColor.data());
        glUniformMatrix4fv(glGetUniformLocation(g_sphereShader, "model"), 1, GL_FALSE, model.data());
        glDrawElements(GL_TRIANGLES, g_sphereIndexCount, GL_UNSIGNED_INT, 0);
    }
    if (hasLeft) {
        model.block<3, 1>(0, 3) = leftPos;
        glUniform3fv(glGetUniformLocation(g_sphereShader, "color"), 1, g_rightSphereColor.data());
        glUniformMatrix4fv(glGetUniformLocation(g_sphereShader, "model"), 1, GL_FALSE, model.data());
        glDrawElements(GL_TRIANGLES, g_sphereIndexCount, GL_UNSIGNED_INT, 0);
    }

    glBindVertexArray(0);
    glUseProgram(0);
}








// tools functions
// OpenGL matrix to Eigen Matrix
Eigen::Matrix4f VRMatrixToEigen(const vr::HmdMatrix44_t& mat) {
    Eigen::Matrix4f eigenMat;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            eigenMat(i, j) = mat.m[i][j];
    return eigenMat;
}

Eigen::Matrix4f VRTransformToEigen(const vr::HmdMatrix34_t& mat) {
    Eigen::Matrix4f eigenMat = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 4; ++j)
            eigenMat(i, j) = mat.m[i][j];
    return eigenMat;
}

// create VR render texture/frame buffer
void createVRTexture(GLuint& texture, GLuint& fbo, GLuint& depthBuffer) {
    // create clolor texture
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, RENDER_WIDTH, RENDER_HEIGHT, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    // create frame buffer object
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, texture, 0);

    // depth buffer and stencil buffer
    glGenRenderbuffers(1, &depthBuffer);
    glBindRenderbuffer(GL_RENDERBUFFER, depthBuffer);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, RENDER_WIDTH, RENDER_HEIGHT);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, depthBuffer);

    // check FBO
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        LOG_FATAL("Fail to create frame buffer!");

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

// init OpenVR
bool InitVR() {
    vr::EVRInitError eError = vr::VRInitError_None;
    g_pHMD = vr::VR_Init(&eError, vr::VRApplication_Scene);
    if (eError != vr::VRInitError_None) {
        LOG_FATAL("Fail to initialize OpenVR: ", vr::VR_GetVRInitErrorAsEnglishDescription(eError));
        return false;
    }

    // get VR compositor
    g_pCompositor = vr::VRCompositor();
    if (!g_pCompositor) {
        LOG_FATAL("Fail to get VR compositor!");
        return false;
    }

    LOG_DEBUG("OpenVR initializition successful!");
    return true;
}

// init GLFW and GLAD
GLFWwindow* SetOpenGLAndWindow() {
    Window::GetInstance()->Initialize(RENDER_WIDTH, RENDER_HEIGHT);

    glViewport(0, 0, WIDTH, HEIGHT); GL_CHECK_ERROR();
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

// render for one eye
void render(vr::Hmd_Eye eye, GLuint fbo, Skybox& skybox, ObjMesh& obj_mesh, GLuint obj_vao, Shader& obj_shader, TetMesh& tet_mesh, GLuint tet_vao, Shader& tet_shader, GLuint floor_vao, Shader& floor_shader, mat4f& model, mat4f& floor_model, mat4f& view) {
    // bind framebuffer, render to VR texture
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glViewport(0, 0, RENDER_WIDTH, RENDER_HEIGHT);
    glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    Eigen::Matrix4f projMatrix = VRMatrixToEigen(g_pHMD->GetProjectionMatrix(eye, 0.1f, 100.0f));
    skybox.Render(view, projMatrix);


    // obj mesh
    obj_shader.Bind();
    obj_shader.SetMat4("model", model, false);
    obj_shader.SetMat4("view", view, false);
    obj_shader.SetMat4("projection", projMatrix, false);
    glBindVertexArray(obj_vao);
    for (const auto& subMesh : obj_mesh.subMeshes) {
        glDrawElements(GL_TRIANGLES, subMesh.indexCount, GL_UNSIGNED_INT,
            (void*)(subMesh.startIndex * sizeof(int)));
    }
    glBindVertexArray(0);
    obj_shader.Unbind();

    // tet mesh
    tet_shader.Bind();
    tet_shader.SetMat4("model", model, false);
    tet_shader.SetMat4("view", view, false);
    tet_shader.SetMat4("projection", projMatrix, false);
    tet_shader.SetVec4("color", vec4f(1.0, 1.0, 1.0, 1.0));
    glBindVertexArray(tet_vao);
    glDrawElements(GL_LINES, tet_mesh.edges.size() * 2, GL_UNSIGNED_INT, 0);
    glBindVertexArray(0);
    tet_shader.Unbind();

    // floor
    floor_shader.Bind();
    floor_shader.SetMat4("model", floor_model, false);
    floor_shader.SetMat4("view", view, false);
    floor_shader.SetMat4("projection", projMatrix, false);
    glBindVertexArray(floor_vao);
    glDrawElements(GL_TRIANGLES, 6, GL_UNSIGNED_INT, 0);
    glBindVertexArray(0);
    floor_shader.Unbind();
}






int main() {
    // initialize all modules
    if (!InitVR()) return -1;
    GLFWwindow* window = SetOpenGLAndWindow();
    if (!window) return -1;
    glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);

    createVRTexture(g_VRTextureLeft, g_FBOLeft, g_DepthBufferLeft);
    createVRTexture(g_VRTextureRight, g_FBORight, g_DepthBufferRight);


    LoadSceneData();

    // model matrix
    mat4f model = Transform::Rotate(90.0, vec3f(0.0, 1.0, 0.0));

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
    Loader::LoadTet(tet_mesh, scene_data.tet_path);
    GLuint tet_vao, tet_vbo, tet_ebo;
    TetRender::CreateWireframeBuffers(tet_mesh, tet_vao, tet_vbo, tet_ebo);
    Shader tet_shader("glsl/tet_wireframe.vert", "glsl/tet_wireframe.frag");


    // input 
    Input input(window);
    input.EnableVR(g_pHMD);
    // camera
    Camera camera;
    camera.SetPerspective(Transform::Radians(45.0f), (float)RENDER_WIDTH / RENDER_HEIGHT, 0.1f, 100.0f);


    Deformation deformation = Deformation();
    deformation.Initialize(obj_mesh, tet_mesh, input, model, RENDER_WIDTH, RENDER_HEIGHT);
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



    // vr ui panel
    VRUIPanel vrPanel;
    vrPanel.Initialize(1.8f, 3.2f, 2560, 2560, Eigen::Vector3f(0.0f, 1.2f, -1.2f));

    GUI::Editor editor;
    editor.Initialize(window);


    InitSphereRenderer();


    // render loop
    Eigen::Matrix4f offset = Eigen::Matrix4f::Identity();
    auto lastTime = std::chrono::high_resolution_clock::now();
    while (Window::GetInstance()->Update()) {
        // get core real time data
        vr::TrackedDevicePose_t trackedPose[vr::k_unMaxTrackedDeviceCount];
        g_pCompositor->WaitGetPoses(trackedPose, vr::k_unMaxTrackedDeviceCount, nullptr, 0);


      


        // calculate view matrix(based on VR pose)
        // get VR pose matrix
        Eigen::Matrix4f hmdPose = Eigen::Matrix4f::Identity();
        bool hmdValid = trackedPose[vr::k_unTrackedDeviceIndex_Hmd].bPoseIsValid;
        if (hmdValid) {
            const vr::HmdMatrix34_t& mat = trackedPose[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking;
            // 4x4 3x4 -> 4x4
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 4; ++j) {
                    hmdPose(i, j) = mat.m[i][j];
                }
            }
            // 4 (0,0,0,1)
        }
        else {
            // default break, if VR was not tracked
            hmdPose = Eigen::Matrix4f::Identity();
        }
        offset.block<3, 1>(0, 3) = Eigen::Vector3f(0.0f, -1.4f, 1.0f);
        hmdPose = offset * hmdPose;

        // eye offset matrix 
        Eigen::Matrix4f eyeOffsetLeft = VRTransformToEigen(g_pHMD->GetEyeToHeadTransform(vr::Eye_Left));
        Eigen::Matrix4f eyeOffsetRight = VRTransformToEigen(g_pHMD->GetEyeToHeadTransform(vr::Eye_Right));

        // view matrix = the inverse of (VR pose matrix * eye offset matrix)
        Eigen::Matrix4f viewLeft = (hmdPose * eyeOffsetLeft).inverse();
        Eigen::Matrix4f viewRight = (hmdPose * eyeOffsetRight).inverse();






        // calculate the position and direction vector of left eye
        Eigen::Matrix4f invViewLeft = viewLeft.inverse();
        Eigen::Vector3f eyePos = invViewLeft.block<3, 1>(0, 3);
        Eigen::Vector3f forward = -invViewLeft.block<3, 1>(0, 2).normalized();
        vec3f camPos(eyePos.x(), eyePos.y(), eyePos.z());
        vec3f camTarget = camPos + forward;

        // update camera position and direction
        camera.SetLookAt(camPos, camTarget, vec3f(0.0f, 1.0f, 0.0f));




        auto currentTime = std::chrono::high_resolution_clock::now();
        float deltaTime = std::chrono::duration<float>(currentTime - lastTime).count();
        lastTime = currentTime;

        deformation.Update(obj_mesh, tet_mesh, model, input, camera);
        ObjRender::UpdateVertexBuffer(obj_mesh, obj_vbo, obj_ebo);
        TetRender::UpdateVertexBuffer(tet_mesh, tet_vbo, tet_ebo);


        // update control panel texture(per frame)
        vrPanel.UpdateTexture([&]() {
            editor.DrawPropertiesPanelOnly(deformation, camera, obj_mesh, tet_mesh);
        });


        // left
        render(vr::Eye_Left, g_FBOLeft, skybox, obj_mesh, obj_vao, obj_shader, tet_mesh, tet_vao, tet_shader, floor_vao, floor_shader, model, m, viewLeft);
        glBindFramebuffer(GL_FRAMEBUFFER, g_FBOLeft);
        Eigen::Matrix4f projLeft = VRMatrixToEigen(g_pHMD->GetProjectionMatrix(vr::Eye_Left, 0.1f, 100.0f));
        vrPanel.Render(viewLeft, projLeft);
        RenderHandSpheres(input, viewLeft, projLeft, offset);
        // render queue playback(left eye) 
        glBindFramebuffer(GL_FRAMEBUFFER, g_FBOLeft);
        glViewport(0, 0, RENDER_WIDTH, RENDER_HEIGHT);
        glEnable(GL_DEPTH_TEST);
        RenderContext leftCtx{ g_FBOLeft, (int)RENDER_WIDTH, (int)RENDER_HEIGHT, viewLeft, projLeft };
        RenderQueue::Get().ExecuteAll(leftCtx);



        input.UpdateVRContext(&camera, projLeft, RENDER_WIDTH, RENDER_HEIGHT);
        vrPanel.ProcessInput(input, viewLeft, projLeft);
        

        // right
        render(vr::Eye_Right, g_FBORight, skybox, obj_mesh, obj_vao, obj_shader, tet_mesh, tet_vao, tet_shader, floor_vao, floor_shader, model, m, viewRight);
        glBindFramebuffer(GL_FRAMEBUFFER, g_FBORight);
        Eigen::Matrix4f projRight = VRMatrixToEigen(g_pHMD->GetProjectionMatrix(vr::Eye_Right, 0.1f, 100.0f));
        vrPanel.Render(viewRight, projRight);
        RenderHandSpheres(input, viewRight, projRight, offset);
        // render queue playback(right eye)
        glBindFramebuffer(GL_FRAMEBUFFER, g_FBORight);
        glViewport(0, 0, RENDER_WIDTH, RENDER_HEIGHT);
        RenderContext rightCtx{ g_FBORight, (int)RENDER_WIDTH, (int)RENDER_HEIGHT, viewRight, projRight };
        RenderQueue::Get().ExecuteAll(rightCtx);


        // clear render queue
        RenderQueue::Get().Clear();


        // submit to VR
        vr::Texture_t texLeft = { (void*)(uintptr_t)g_VRTextureLeft, vr::TextureType_OpenGL, vr::ColorSpace_Gamma };
        vr::Texture_t texRight = { (void*)(uintptr_t)g_VRTextureRight, vr::TextureType_OpenGL, vr::ColorSpace_Gamma };
        g_pCompositor->Submit(vr::Eye_Left, &texLeft, nullptr);
        g_pCompositor->Submit(vr::Eye_Right, &texRight, nullptr);



#ifdef USE_DEBUG_WINDOW
        // debug window
        glBindFramebuffer(GL_READ_FRAMEBUFFER, g_FBOLeft);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
        glBlitFramebuffer(0, 0, RENDER_WIDTH, RENDER_HEIGHT,
            0, 0, WIDTH, HEIGHT,
            GL_COLOR_BUFFER_BIT, GL_LINEAR);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
#endif

    }

    // release resources
    glDeleteFramebuffers(1, &g_FBOLeft);
    glDeleteFramebuffers(1, &g_FBORight);
    glDeleteTextures(1, &g_VRTextureLeft);
    glDeleteTextures(1, &g_VRTextureRight);
    glDeleteRenderbuffers(1, &g_DepthBufferLeft);
    glDeleteRenderbuffers(1, &g_DepthBufferRight);


    skybox.Destroy();


    // close OpenVR + GLFW 
    vr::VR_Shutdown();
    glfwDestroyWindow(window);
    glfwTerminate();

    return 0;
}