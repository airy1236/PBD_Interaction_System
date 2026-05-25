#ifndef __SHADER_H__
#define __SHADER_H__

#include <sstream>
#include <fstream>

#include "../common/common.h"

class Shader {
public:

	Shader(const char* vertex_path, const char* fragment_path, const char* geometry_path = nullptr);

	~Shader();

	GLuint GetProgram();

	void Bind();
	void Unbind();

	void SetBool(const std::string& nmae, bool value);

	void SetInt(const std::string& name, int value);

	void SetFloat(const std::string& name, float value);

	void SetVec2(const std::string& name, const Eigen::Vector2f& value);
	void SetVec2(const std::string& name, float x, float y);

	void SetVec3(const std::string& name, const Eigen::Vector3f& value);
	void SetVec3(const std::string& name, float x, float y, float z);

	void SetVec4(const std::string& name, const Eigen::Vector4f& value);
	void SetVec4(const std::string& name, float x, float y, float z, float w);

	void SetMat2(const std::string& name, const Eigen::Matrix2f& vlaue, bool transpose);

	void SetMat3(const std::string& name, const Eigen::Matrix3f& value, bool transpose);

	void SetMat4(const std::string& name, const Eigen::Matrix4f& value, bool transpose);

private:

	void CheckShaderError(int target, std::string mode);

	GLuint program;

};

class ComputeShader {
public:
	ComputeShader(const char* computePath);

	void Bind();
	void Unbind();

	GLuint GetProgram();
	
	void SetBool(const std::string& nmae, bool value);

	void SetInt(const std::string& name, int value);

	void SetFloat(const std::string& name, float value);

	void SetVec2(const std::string& name, const Eigen::Vector2f& value);
	void SetVec2(const std::string& name, float x, float y);

	void SetVec3(const std::string& name, const Eigen::Vector3f& value);
	void SetVec3(const std::string& name, float x, float y, float z);

	void SetVec4(const std::string& name, const Eigen::Vector4f& value);
	void SetVec4(const std::string& name, float x, float y, float z, float w);

	void SetMat2(const std::string& name, const Eigen::Matrix2f& vlaue, bool transpose);

	void SetMat3(const std::string& name, const Eigen::Matrix3f& value, bool transpose);

	void SetMat4(const std::string& name, const Eigen::Matrix4f& value, bool transpose);

private:
	GLuint program;

	void CheckShaderError(int target, const std::string mode);

};


#endif