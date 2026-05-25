#include "skybox.h"

#include "../common/transform.hpp"

#define STB_IMAGE_IMPLEMENTATION
#include <stb_image/stb_image.h>

// skybox vertex data (unit cube, only position)
static const float skyboxVertices[] = {
    -1.0f,  1.0f, -1.0f,
    -1.0f, -1.0f, -1.0f,
     1.0f, -1.0f, -1.0f,
     1.0f, -1.0f, -1.0f,
     1.0f,  1.0f, -1.0f,
    -1.0f,  1.0f, -1.0f,

    -1.0f, -1.0f,  1.0f,
    -1.0f, -1.0f, -1.0f,
    -1.0f,  1.0f, -1.0f,
    -1.0f,  1.0f, -1.0f,
    -1.0f,  1.0f,  1.0f,
    -1.0f, -1.0f,  1.0f,

     1.0f, -1.0f, -1.0f,
     1.0f, -1.0f,  1.0f,
     1.0f,  1.0f,  1.0f,
     1.0f,  1.0f,  1.0f,
     1.0f,  1.0f, -1.0f,
     1.0f, -1.0f, -1.0f,

    -1.0f, -1.0f,  1.0f,
    -1.0f,  1.0f,  1.0f,
     1.0f,  1.0f,  1.0f,
     1.0f,  1.0f,  1.0f,
     1.0f, -1.0f,  1.0f,
    -1.0f, -1.0f,  1.0f,

    -1.0f,  1.0f, -1.0f,
     1.0f,  1.0f, -1.0f,
     1.0f,  1.0f,  1.0f,
     1.0f,  1.0f,  1.0f,
    -1.0f,  1.0f,  1.0f,
    -1.0f,  1.0f, -1.0f,

    -1.0f, -1.0f, -1.0f,
    -1.0f, -1.0f,  1.0f,
     1.0f, -1.0f, -1.0f,
     1.0f, -1.0f, -1.0f,
    -1.0f, -1.0f,  1.0f,
     1.0f, -1.0f,  1.0f
};

// view matrices for 6 faces of a cube map
static const mat4f captureViews[] = {
    Transform::LookAt(vec3f(0.0f, 0.0f, 0.0f), vec3f(1.0f, 0.0f, 0.0f), vec3f(0.0f, -1.0f, 0.0f)),
    Transform::LookAt(vec3f(0.0f, 0.0f, 0.0f), vec3f(-1.0f, 0.0f, 0.0f), vec3f(0.0f, -1.0f, 0.0f)),
    Transform::LookAt(vec3f(0.0f, 0.0f, 0.0f), vec3f(0.0f, 1.0f, 0.0f), vec3f(0.0f, 0.0f, 1.0f)),
    Transform::LookAt(vec3f(0.0f, 0.0f, 0.0f), vec3f(0.0f, -1.0f, 0.0f), vec3f(0.0f, 0.0f, -1.0f)),
    Transform::LookAt(vec3f(0.0f, 0.0f, 0.0f), vec3f(0.0f, 0.0f, 1.0f), vec3f(0.0f, -1.0f, 0.0f)),
    Transform::LookAt(vec3f(0.0f, 0.0f, 0.0f), vec3f(0.0f, 0.0f, -1.0f), vec3f(0.0f, -1.0f, 0.0f))
};

Skybox::Skybox()
    : hdrTexture(0), cubemapTexture(0), irradianceMap(0),
    captureFBO(0), captureRBO(0), skyboxVAO(0), skyboxVBO(0),
    skyboxShader(nullptr), equirectToCubemapShader(nullptr), irradianceShader(nullptr) {
}

Skybox::~Skybox() {
    Destroy();
}

void Skybox::Initialize(const char* hdriPath, int cubemapSize, int irradianceSize) {
    // create skybox mesh
    CreateSkyboxMesh();

    // load HDR and convert to cubic map
    ConvertEquirectangularToCubemap(hdriPath, cubemapSize);

    // generate irradiance cube map
    GenerateIrradianceMap(irradianceSize);

    // load the skybox rendering shader
    skyboxShader = new Shader("glsl/skybox.vert", "glsl/skybox.frag");
}

void Skybox::CreateSkyboxMesh() {
    glGenVertexArrays(1, &skyboxVAO);
    glGenBuffers(1, &skyboxVBO);
    glBindVertexArray(skyboxVAO);
    glBindBuffer(GL_ARRAY_BUFFER, skyboxVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(skyboxVertices), &skyboxVertices, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
    glBindVertexArray(0);
}

GLuint Skybox::LoadHDRTexture(const char* hdriPath) {
    stbi_set_flip_vertically_on_load(true);
    int width, height, nrComponents;
    float* data = stbi_loadf(hdriPath, &width, &height, &nrComponents, 0);

    GLuint textureID;
    if (data) {
        glGenTextures(1, &textureID);
        glBindTexture(GL_TEXTURE_2D, textureID);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB16F, width, height, 0, GL_RGB, GL_FLOAT, data);

        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

        stbi_image_free(data);
    }
    else {
        std::cerr << "Failed to load HDR texture: " << hdriPath << std::endl;
        stbi_image_free(data);
        textureID = 0;
    }
    stbi_set_flip_vertically_on_load(false);
    return textureID;
}

void Skybox::ConvertEquirectangularToCubemap(const char* hdriPath, int cubemapSize) {
    // load HDR texture
    hdrTexture = LoadHDRTexture(hdriPath);
    if (hdrTexture == 0) return;

    // create a cubic texture map
    glGenTextures(1, &cubemapTexture);
    glBindTexture(GL_TEXTURE_CUBE_MAP, cubemapTexture);
    for (unsigned int i = 0; i < 6; ++i) {
        glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, 0, GL_RGB16F, cubemapSize, cubemapSize, 0, GL_RGB, GL_FLOAT, nullptr);
    }
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    // create a capture for FBO and RBO
    glGenFramebuffers(1, &captureFBO);
    glGenRenderbuffers(1, &captureRBO);
    glBindFramebuffer(GL_FRAMEBUFFER, captureFBO);
    glBindRenderbuffer(GL_RENDERBUFFER, captureRBO);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, cubemapSize, cubemapSize);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, captureRBO);

    // load the conversion shader and perform the conversion
    equirectToCubemapShader = new Shader("glsl/equirect_to_cubemap.vert", "glsl/equirect_to_cubemap.frag");
    equirectToCubemapShader->Bind();
    equirectToCubemapShader->SetInt("equirectangularMap", 0);
    equirectToCubemapShader->SetMat4("projection", Transform::Perspective(PI / 2.0f, 1.0f, 0.1f, 10.0f), false);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, hdrTexture);

    glViewport(0, 0, cubemapSize, cubemapSize);
    glBindFramebuffer(GL_FRAMEBUFFER, captureFBO);
    for (unsigned int i = 0; i < 6; ++i) {
        equirectToCubemapShader->SetMat4("view", captureViews[i], false);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, cubemapTexture, 0);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glBindVertexArray(skyboxVAO);
        glDrawArrays(GL_TRIANGLES, 0, 36);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, VIEWPORT_WIDTH, VIEWPORT_HEIGHT); // restore original viewport
}

void Skybox::GenerateIrradianceMap(int irradianceSize) {
    // create an irradiance cube map
    glGenTextures(1, &irradianceMap);
    glBindTexture(GL_TEXTURE_CUBE_MAP, irradianceMap);
    for (unsigned int i = 0; i < 6; ++i) {
        glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, 0, GL_RGB16F, irradianceSize, irradianceSize, 0, GL_RGB, GL_FLOAT, nullptr);
    }
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    // bind FBO
    glBindFramebuffer(GL_FRAMEBUFFER, captureFBO);
    glBindRenderbuffer(GL_RENDERBUFFER, captureRBO);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, irradianceSize, irradianceSize);

    // load the irradiance convolution shader
    irradianceShader = new Shader("glsl/irradiance.vert", "glsl/irradiance.frag");
    irradianceShader->Bind();
    irradianceShader->SetInt("environmentMap", 0);
    irradianceShader->SetMat4("projection", Transform::Perspective(PI / 2.0f, 1.0f, 0.1f, 10.0f), false);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_CUBE_MAP, cubemapTexture);

    glViewport(0, 0, irradianceSize, irradianceSize);
    glBindFramebuffer(GL_FRAMEBUFFER, captureFBO);
    for (unsigned int i = 0; i < 6; ++i) {
        irradianceShader->SetMat4("view", captureViews[i], false);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, irradianceMap, 0);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glBindVertexArray(skyboxVAO);
        glDrawArrays(GL_TRIANGLES, 0, 36);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, VIEWPORT_WIDTH, VIEWPORT_HEIGHT); // restore original viewport
}

void Skybox::Render(const mat4f& viewMatrix, const mat4f& projectionMatrix) {
    // skybox rendering: Turn off depth writing and use a smaller depth value (GL_LEQUAL)
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);

    skyboxShader->Bind();
    // remove the translation component of the view matrix (sky box always in camera position)
    mat4f skyboxView = viewMatrix;
    skyboxView.block<3, 1>(0, 3) = vec3f(0.0f, 0.0f, 0.0f);
    skyboxShader->SetMat4("view", skyboxView, false);
    skyboxShader->SetMat4("projection", projectionMatrix, false);
    skyboxShader->SetInt("skybox", 0);

    // bind cube texture and render
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_CUBE_MAP, cubemapTexture);
    glBindVertexArray(skyboxVAO);
    glDrawArrays(GL_TRIANGLES, 0, 36);

    // restore depth settings
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glBindVertexArray(0);
    skyboxShader->Unbind();
}

void Skybox::Destroy() {
    // release Shader
    if (skyboxShader) delete skyboxShader;
    if (equirectToCubemapShader) delete equirectToCubemapShader;
    if (irradianceShader) delete irradianceShader;

    // release OpenGL resources
    glDeleteTextures(1, &hdrTexture);
    glDeleteTextures(1, &cubemapTexture);
    glDeleteTextures(1, &irradianceMap);
    glDeleteFramebuffers(1, &captureFBO);
    glDeleteRenderbuffers(1, &captureRBO);
    glDeleteVertexArrays(1, &skyboxVAO);
    glDeleteBuffers(1, &skyboxVBO);

    // reset members
    hdrTexture = cubemapTexture = irradianceMap = 0;
    captureFBO = captureRBO = skyboxVAO = skyboxVBO = 0;
    skyboxShader = equirectToCubemapShader = irradianceShader = nullptr;
}