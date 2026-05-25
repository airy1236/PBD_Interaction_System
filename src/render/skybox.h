#ifndef _SKYBOX_H_
#define _SKYBOX_H_

#include "../common/common.h"
#include "shader.h"

class Skybox {
public:
    Skybox();
    ~Skybox();

    void Initialize(const char* hdriPath, int cubemapSize = 1024, int irradianceSize = 32);

    void Render(const mat4f& viewMatrix, const mat4f& projectionMatrix);

    void Destroy();

    GLuint GetCubemapTexture() const { return cubemapTexture; }
    GLuint GetIrradianceMap() const { return irradianceMap; }

private:
    void CreateSkyboxMesh();

    void ConvertEquirectangularToCubemap(const char* hdriPath, int cubemapSize);

    void GenerateIrradianceMap(int irradianceSize);

    GLuint LoadHDRTexture(const char* hdriPath);

    // OpenGL resources
    GLuint hdrTexture = 0;          // original HDR texture
    GLuint cubemapTexture = 0;      // skybox cube texture
    GLuint irradianceMap = 0;       // irradiance cube map
    GLuint captureFBO = 0;          // cube texture capture FBO
    GLuint captureRBO = 0;          // depth buffer RBO
    GLuint skyboxVAO = 0;           // skybox VAO
    GLuint skyboxVBO = 0;           // skybox VBO

    // shaders
    Shader* skyboxShader = nullptr;               // skybox rendering shader
    Shader* equirectToCubemapShader = nullptr;    // HDR to cube map shader
    Shader* irradianceShader = nullptr;           // irradiance convolution shader
};

#endif