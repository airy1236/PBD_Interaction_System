#include "vr_ui_panel.h"

#include <imgui/imgui.h>
#include <imgui/imgui_impl_glfw.h>
#include <imgui/imgui_impl_opengl3.h>

#include "../../application/input.h"

static const char* vertexShaderSource = R"(
    #version 460 core
    layout(location = 0) in vec3 aPos;
    layout(location = 1) in vec2 aTexCoord;
    out vec2 TexCoord;
    uniform mat4 model;
    uniform mat4 view;
    uniform mat4 projection;
    void main() {
        gl_Position = projection * view * model * vec4(aPos, 1.0);
        TexCoord = aTexCoord;
    }
)";

static const char* fragmentShaderSource = R"(
    #version 460 core
    in vec2 TexCoord;
    out vec4 FragColor;
    uniform sampler2D uiTexture;
    void main() {
        FragColor = texture(uiTexture, TexCoord);
    }
)";

VRUIPanel::VRUIPanel()
    : m_vao(0), m_vbo(0), m_ebo(0), m_shaderProgram(0),
    m_worldWidth(0), m_worldHeight(0), m_position(Eigen::Vector3f::Zero()),
    m_fbo(0), m_textureID(0), m_depthRBO(0), m_texWidth(0), m_texHeight(0) {
}

VRUIPanel::~VRUIPanel() {
    if (m_vao) glDeleteVertexArrays(1, &m_vao);
    if (m_vbo) glDeleteBuffers(1, &m_vbo);
    if (m_ebo) glDeleteBuffers(1, &m_ebo);
    if (m_shaderProgram) glDeleteProgram(m_shaderProgram);
    if (m_fbo) glDeleteFramebuffers(1, &m_fbo);
    if (m_textureID) glDeleteTextures(1, &m_textureID);
    if (m_depthRBO) glDeleteRenderbuffers(1, &m_depthRBO);
}

void VRUIPanel::Initialize(float worldWidth, float worldHeight, int texWidth, int texHeight, const Eigen::Vector3f& position) {
    m_worldWidth = worldWidth;
    m_worldHeight = worldHeight;
    m_texWidth = texWidth;
    m_texHeight = texHeight;
    m_position = position;

    // create FBO and texture
    glGenFramebuffers(1, &m_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, m_fbo);

    glGenTextures(1, &m_textureID);
    glBindTexture(GL_TEXTURE_2D, m_textureID);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, m_texWidth, m_texHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m_textureID, 0);

    glGenRenderbuffers(1, &m_depthRBO);
    glBindRenderbuffer(GL_RENDERBUFFER, m_depthRBO);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, m_texWidth, m_texHeight);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, m_depthRBO);

    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        std::cerr << "VRUIPanel FBO incomplete!" << std::endl;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    createQuad();
    createShader();
}

void VRUIPanel::createQuad() {
    float halfW = m_worldWidth * 0.5f;
    float halfH = m_worldHeight * 0.5f;
    float vertices[] = {
        // position           // texture coordination
        -halfW,  halfH, 0.0f, 0.0f, 1.0f,
        -halfW, -halfH, 0.0f, 0.0f, 0.0f,
         halfW, -halfH, 0.0f, 1.0f, 0.0f,
         halfW,  halfH, 0.0f, 1.0f, 1.0f
    };
    unsigned int indices[] = { 0,1,2, 0,2,3 };

    glGenVertexArrays(1, &m_vao);
    glGenBuffers(1, &m_vbo);
    glGenBuffers(1, &m_ebo);

    glBindVertexArray(m_vao);
    glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(indices), indices, GL_STATIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glBindVertexArray(0);
}

void VRUIPanel::createShader() {
    auto compileShader = [](GLenum type, const char* source) -> GLuint {
        GLuint shader = glCreateShader(type);
        glShaderSource(shader, 1, &source, nullptr);
        glCompileShader(shader);
        int success;
        glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
        if (!success) {
            char infoLog[512];
            glGetShaderInfoLog(shader, 512, nullptr, infoLog);
            std::cerr << "Shader compile error: " << infoLog << std::endl;
        }
        return shader;
        };
    GLuint vs = compileShader(GL_VERTEX_SHADER, vertexShaderSource);
    GLuint fs = compileShader(GL_FRAGMENT_SHADER, fragmentShaderSource);
    m_shaderProgram = glCreateProgram();
    glAttachShader(m_shaderProgram, vs);
    glAttachShader(m_shaderProgram, fs);
    glLinkProgram(m_shaderProgram);
    int success;
    glGetProgramiv(m_shaderProgram, GL_LINK_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetProgramInfoLog(m_shaderProgram, 512, nullptr, infoLog);
        std::cerr << "Program link error: " << infoLog << std::endl;
    }
    glDeleteShader(vs);
    glDeleteShader(fs);
}

void VRUIPanel::UpdateTexture(const std::function<void()>& uiDrawFunc) {
    if (!m_fbo) return;

    GLint oldFBO, oldViewport[4];
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &oldFBO);
    glGetIntegerv(GL_VIEWPORT, oldViewport);

    glBindFramebuffer(GL_FRAMEBUFFER, m_fbo);
    glViewport(0, 0, m_texWidth, m_texHeight);
    glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    ImGuiIO& io = ImGui::GetIO();
    ImVec2 oldDisplaySize = io.DisplaySize;
    io.DisplaySize = ImVec2((float)m_texWidth, (float)m_texHeight);

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    uiDrawFunc();   // call: Editor::DrawPropertiesPanelOnly

    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    
    // recover
    io.DisplaySize = oldDisplaySize;
    glBindFramebuffer(GL_FRAMEBUFFER, oldFBO);
    glViewport(oldViewport[0], oldViewport[1], oldViewport[2], oldViewport[3]);
}

void VRUIPanel::Render(const Eigen::Matrix4f& view, const Eigen::Matrix4f& proj) const {
    if (!m_shaderProgram || m_textureID == 0) return;

    // save current state of OpenGL
    GLint oldDepthTest, oldDepthFunc, oldDepthMask;
    glGetIntegerv(GL_DEPTH_TEST, &oldDepthTest);
    glGetIntegerv(GL_DEPTH_FUNC, &oldDepthFunc);
    glGetBooleanv(GL_DEPTH_WRITEMASK, (GLboolean*)&oldDepthMask);

    GLint oldBlend, oldSrcBlend, oldDstBlend;
    glGetIntegerv(GL_BLEND, &oldBlend);
    glGetIntegerv(GL_BLEND_SRC_ALPHA, &oldSrcBlend);
    glGetIntegerv(GL_BLEND_DST_ALPHA, &oldDstBlend);

    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    model.block<3, 1>(0, 3) = m_position;

    glUseProgram(m_shaderProgram);
    glUniformMatrix4fv(glGetUniformLocation(m_shaderProgram, "model"), 1, GL_FALSE, model.data());
    glUniformMatrix4fv(glGetUniformLocation(m_shaderProgram, "view"), 1, GL_FALSE, view.data());
    glUniformMatrix4fv(glGetUniformLocation(m_shaderProgram, "projection"), 1, GL_FALSE, proj.data());
    glUniform1i(glGetUniformLocation(m_shaderProgram, "uiTexture"), 0);

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, m_textureID);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);

    glBindVertexArray(m_vao);
    glDrawElements(GL_TRIANGLES, 6, GL_UNSIGNED_INT, 0);
    glBindVertexArray(0);

    if (!oldBlend) glDisable(GL_BLEND);
    if (!oldDepthTest) glDisable(GL_DEPTH_TEST);
    glDepthFunc(oldDepthFunc);
    glDepthMask(oldDepthMask);
    glUseProgram(0);
}

bool VRUIPanel::Raycast(const Eigen::Vector3f& origin, const Eigen::Vector3f& direction, float& u, float& v) const {
    // calculate 4 corners of panel(world space) 
    float halfW = m_worldWidth * 0.5f;
    float halfH = m_worldHeight * 0.5f;
    std::vector<Eigen::Vector3f> corners(4);
    corners[0] = m_position + Eigen::Vector3f(-halfW, halfH, 0);  // left up
    corners[1] = m_position + Eigen::Vector3f(-halfW, -halfH, 0); // left down
    corners[2] = m_position + Eigen::Vector3f(halfW, -halfH, 0);  // right down
    corners[3] = m_position + Eigen::Vector3f(halfW, halfH, 0);   // right up

    // intersection
    std::vector<std::vector<int>> triangles = { {0,1,2}, {0,2,3} };
    for (const auto& tri : triangles) {
        const Eigen::Vector3f& v0 = corners[tri[0]];
        const Eigen::Vector3f& v1 = corners[tri[1]];
        const Eigen::Vector3f& v2 = corners[tri[2]];
        Eigen::Vector3f e1 = v1 - v0;
        Eigen::Vector3f e2 = v2 - v0;
        Eigen::Vector3f pvec = direction.cross(e2);
        float det = e1.dot(pvec);
        if (fabs(det) < 1e-8) continue;
        float invDet = 1.0f / det;
        Eigen::Vector3f tvec = origin - v0;
        float uu = tvec.dot(pvec) * invDet;
        if (uu < 0.0f || uu > 1.0f) continue;
        Eigen::Vector3f qvec = tvec.cross(e1);
        float vv = direction.dot(qvec) * invDet;
        if (vv < 0.0f || uu + vv > 1.0f) continue;
        float t = e2.dot(qvec) * invDet;
        if (t <= 0.0f) continue;

        // if hit
        Eigen::Vector3f hitPoint = origin + direction * t;
        Eigen::Vector3f localHit = hitPoint - m_position;
        u = (localHit.x() + halfW) / m_worldWidth;
        v = 1.0f - (localHit.y() + halfH) / m_worldHeight;
        return true;
    }
    return false;
}

void VRUIPanel::ProcessInput(const Input& input, const Eigen::Matrix4f& view, const Eigen::Matrix4f& proj) {
        // get right controller ray
    Eigen::Vector3f rayOrigin, rayDir;
    if (!input.GetRightHandWorldPos(rayOrigin) || !input.GetRightHandWorldDir(rayDir)) {
        // fail to get right controller
        ImGuiIO& io = ImGui::GetIO();
        io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
        m_isHovered = false;
        return;
    }

    // intersection of radiation and panel
    float u, v;
    bool hit = Raycast(rayOrigin, rayDir, u, v);
    ImGuiIO& io = ImGui::GetIO();

    if (hit) {
        // UV coordination -> texture coordination
        float mouseX = u * m_texWidth;
        float mouseY = v * m_texHeight;
        io.AddMousePosEvent(mouseX, mouseY);
        m_isHovered = true;
        m_lastMousePos = Eigen::Vector2f(mouseX, mouseY);
    } else {
        // if not hit
        io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
        m_isHovered = false;
    }

    // left trigger
    bool triggerPressed = input.IsRightTriggerPressed();
    static bool lastTriggerState = false;
    if (triggerPressed != lastTriggerState) {
        io.AddMouseButtonEvent(0, triggerPressed);
        lastTriggerState = triggerPressed;
    }

    if (m_isHovered) {
        ImGui::SetNextFrameWantCaptureMouse(true);
    }
}

