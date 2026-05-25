#ifndef __OPERATION_MANAGER_H__
#define __OPERATION_MANAGER_H__

#include "../../common/common.h"
#include "../../common/transform.hpp"
#include "../../render/mesh.h"
#include "../../application/input.h"
#include "grasping.h"
#include "pressing.h"
#include "cutting.h"

class Collision;

class OperationManager {
	REFLECT_FRIEND
public:
	static const std::string OPERATION_ACTION_NONE;
	static const std::string OPERATION_ACTION_GRASPING;
	static const std::string OPERATION_ACTION_PRESSING;
	static const std::string OPERATION_ACTION_CUTTING;
	// static const std::string OPERATION_ACTION_SUTURING;

	OperationManager() {}
	~OperationManager() {};

	void Initialize(
		Input& input,
		TetMesh& tet_mesh,
		mat4f& modelMatrix,
		const int& window_width,
		const int& window_height,
		Collision* collisionSystem);

	void ProcessOperation(const Input& input, Camera& camera, TetMesh& tet, ObjMesh& obj, bool& isUpdateObjMeshAndTetMesh);

	bool IsBeingOperated(int vertexIndex) {
		return grasping.IsVertexGrasping(vertexIndex) || pressing.IsVertexPressing(vertexIndex);
	}

	void SetOperationMode(std::string op) {
		currentOperationMode = op;
	}

	Grasping GetGraspingObject() {
		return grasping;
	}
	Pressing GetPressingObject() {
		return pressing;
	}
	Cutting GetCuttingObject() {
		return cutting;
	}

	bool IsCuttingPlaneCreated() { return cutting.IsCuttingPlaneCreated(); }
	CuttingPlane GetCuttingPlane() { return cutting.GetCuttingPlane(); }

private:
	static std::string currentOperationMode;

	Grasping grasping;
	Pressing pressing;
	Cutting cutting;

	Collision* collision_system = nullptr;

	bool m_lastLeftTriggerState = false;
};

REFLECT_BEGIN(OperationManager)
	REFLECT_STATIC_FIELD(currentOperationMode, Reflection::Meta::ReadOnly())

	REFLECT_FIELD(grasping)
	REFLECT_FIELD(pressing)
	REFLECT_FIELD(cutting)
REFLECT_END()

#endif