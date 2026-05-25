#ifndef __PRESSING_H__
#define __PRESSING_H__

#include "../../common/common.h"
#include "../../common/transform.hpp"
#include "../../render/mesh.h"
#include "../../render/camera.h"
#include "../ray_cast.hpp"

class Pressing {
	REFLECT_FRIEND
public:
	void Initialize(
		mat4f& modelMatrix,
		const int& window_width,
		const int& window_height);

	void HandelInput(const Input& input, TetMesh& tet, Camera& camera);

	bool IsVertexPressing(int vertexIndex) {
		return isPressing && influencedVerticesList.count(vertexIndex) > 0;
	}

	void EndPress();

private:
	Camera* camera_ = nullptr;
	TetMesh* tet_mesh;
	mat4f modelMatrix = mat4f::Zero();
	int window_width = 0;
	int window_height = 0;



	bool isPressing = false;
	int selectedVertexIndex = -1;
	real selectionRadius = 0.6;
	vec3 pressStartWorldPosition = vec3::Zero();
	vec3 currentPressPosition = vec3::Zero();
	std::vector<vec3> initialLocalPositions;
	std::vector<std::pair<int, real>> influencedVertices;
	std::unordered_map<int, real> influencedVerticesList; // for quick lookup
	real influenceRadius = 0.6;
	real minWeight = 0.05;         // minimum effective weight
	real gaussianSigma = 20.0;     // control the roundness of the sphere
	
	int FindClosestVertex(Ray ray);
	vec3 GetWorldPosition(int index);
	vec3 GetVertexNormal(int index);
	void FindInfluencedVertices(int centerVertexIndex);
	void UpdatePressPosition(double& xpos, double& ypos);
	void UpdateVertexPositions();
	bool IsVertexFacingCamera(int vertexIndex);

	real f_n_magnitude = 0.1; // press force
	real k = 0.0;             // scale factor k = m/Δt²

	vec3 cameraWorldDir = vec3::Zero();
	vec3 cameraLocalDir = vec3::Zero();





	std::string instructions = "instructions";

};

REFLECT_BEGIN(Pressing)
	REFLECT_FIELD(instructions, Reflection::Meta::Tooltip("With the mouse within the viewport area, press the number 2 key and click the left mouse button to apply pressure."))


	REFLECT_FIELD(selectionRadius, Reflection::Meta::Range(0.001f, 1.0f), Reflection::Meta::Tooltip("Touch radius for selecting vertices"))
	REFLECT_FIELD(influenceRadius, Reflection::Meta::Range(0.0f, 1.0f), Reflection::Meta::Tooltip("Radius of influence area"))
	REFLECT_FIELD(minWeight, Reflection::Meta::Range(0.0f, 1.0f), Reflection::Meta::Tooltip("Minimum weight threshold"))
	REFLECT_FIELD(gaussianSigma, Reflection::Meta::Range(0.1f, 50.0f), Reflection::Meta::Tooltip("Control the roundness of the sphere (Gaussian Sigma)"))
	REFLECT_FIELD(f_n_magnitude, Reflection::Meta::Range(0.0f, 5.0f), Reflection::Meta::Tooltip("Press force magnitude"))

	REFLECT_FIELD(isPressing, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(selectedVertexIndex, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(pressStartWorldPosition, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(currentPressPosition, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(k, Reflection::Meta::ReadOnly(), Reflection::Meta::Tooltip("Derived scale factor k = m/dt^2"))
REFLECT_END();
#endif
