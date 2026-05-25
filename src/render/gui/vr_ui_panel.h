#ifndef __VR_UI_PANEL_H__
#define __VR_UI_PANEL_H__

#include <functional>

#include "../../common/common.h"

class Input;

class VRUIPanel {
public:
    VRUIPanel();
    ~VRUIPanel();

    // initialize(world space)
    void Initialize(float worldWidth, float worldHeight, int texWidth, int texHeight, const Eigen::Vector3f& position);

    void UpdateTexture(const std::function<void()>& uiDrawFunc);

    void Render(const Eigen::Matrix4f& view, const Eigen::Matrix4f& proj) const;

    void SetPosition(const Eigen::Vector3f& position) { m_position = position; }

    // interaction
    bool Raycast(const Eigen::Vector3f& origin, const Eigen::Vector3f& direction, float& u, float& v) const;
    void ProcessInput(const Input& input, const Eigen::Matrix4f& view, const Eigen::Matrix4f& proj);

private:
    void createQuad();
    void createShader();

    GLuint m_vao, m_vbo, m_ebo;
    GLuint m_shaderProgram;
    float m_worldWidth, m_worldHeight;
    Eigen::Vector3f m_position;

    GLuint m_fbo, m_textureID, m_depthRBO;
    int m_texWidth, m_texHeight;

    // interaction
    bool m_isHovered = false;
    Eigen::Vector2f m_lastMousePos = Eigen::Vector2f::Zero();
    float m_lastScrollDelta = 0.0f;


    // ray data
    Eigen::Vector3f m_rightRayStart, m_rightRayEnd;
    Eigen::Vector3f m_leftRayStart, m_leftRayEnd;

    // ray render resource
    GLuint m_rayVAO, m_rayVBO;
    GLuint m_rayShaderProgram;
    float RAY_LENGTH = 1.6f;   
    Eigen::Vector3f TIP_OFFSET = Eigen::Vector3f(0.0f, 0.0f, -0.08f);
};

#endif