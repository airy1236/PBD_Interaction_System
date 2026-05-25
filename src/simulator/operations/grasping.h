#ifndef __GRASPING_H__
#define __GRASPING_H__

#include <unordered_map>

#include "../../common/common.h"
#include "../../common/transform.hpp"
#include "../../application/input.h"
#include "../../render/mesh.h"
#include "../../render/camera.h"
#include "../ray_cast.hpp"

class Grasping {
	REFLECT_FRIEND
public:
	void Initialize(
		mat4f& modelMatrix,
		const int& window_width,
		const int& window_height);

	void HandelInput(const Input& input, TetMesh& tet, Camera& camera);


	bool IsVertexGrasping(int vertexIndex) {
		return isGrasping && influencedVerticesList.count(vertexIndex) > 0;
	}

	void EndGrasp();

private:
	Camera* camera_ = nullptr;
	TetMesh* tet_mesh = nullptr;
	mat4f modelMatrix = mat4f::Zero();
	int window_width = 0;
	int window_height = 0;

	


	bool isGrasping = false;
	int selectedVertexIndex = -1;
	real selectionRadius = 0.1;
	vec3 graspStartWorldPosition = vec3::Zero();
	vec3 currentGraspPosition = vec3::Zero();
	std::vector<vec3> initialLocalPositions;
	std::vector<std::pair<int, real>> influencedVertices;
	std::unordered_map<int, real> influencedVerticesList; // for quick lookup
	real influenceRadius = 0.2;
	real influenceFallOff = 1.0;
	real minWeight = 0.05; // minimum effective weight


	int FindClosestVertex(Ray ray);
	vec3 GetWorldPosition(int i);
	vec3 GetVertexNormal(int index);
	void FindInfluencedVertices(int centerVertexIndex);
	void UpdateGraspPosition(double xpos, double ypos);
	void UpdateVertexPositions();





	std::string instructions = "instructions";

};

REFLECT_BEGIN(Grasping)
	REFLECT_FIELD(instructions, Reflection::Meta::Tooltip("With the mouse within the viewport area, press the number 1 key, and then click and drag with the left mouse button."))


	REFLECT_FIELD(selectionRadius, Reflection::Meta::Range(0.001f, 0.1f), Reflection::Meta::Tooltip("Touch radius for selecting vertices"))
	REFLECT_FIELD(influenceRadius, Reflection::Meta::Range(0.0f, 2.0f), Reflection::Meta::Tooltip("Radius of soft selection area"))
	REFLECT_FIELD(influenceFallOff, Reflection::Meta::Range(0.1f, 5.0f), Reflection::Meta::Tooltip("Soft selection falloff power"))
	REFLECT_FIELD(minWeight, Reflection::Meta::Range(0.0f, 1.0f), Reflection::Meta::Tooltip("Minimum weight threshold"))

	REFLECT_FIELD(isGrasping, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(selectedVertexIndex, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(graspStartWorldPosition, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(currentGraspPosition, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(window_width, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(window_height, Reflection::Meta::ReadOnly())

	//REFLECT_METHOD(IsVertexGrasping)
	//REFLECT_METHOD(GetWorldPosition)
	//REFLECT_METHOD(GetVertexNormal)
	//REFLECT_METHOD(FindInfluencedVertices)
REFLECT_END()
#endif