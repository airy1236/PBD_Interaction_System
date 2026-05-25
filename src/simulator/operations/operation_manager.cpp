#include "operation_manager.h"

const std::string OperationManager::OPERATION_ACTION_NONE     = "None";
const std::string OperationManager::OPERATION_ACTION_GRASPING = "Grasping";
const std::string OperationManager::OPERATION_ACTION_PRESSING = "Pressing";
const std::string OperationManager::OPERATION_ACTION_CUTTING  = "Cutting";
// const std::string OperationManager::OPERATION_ACTION_SUTURING = "Suturing";

std::string OperationManager::currentOperationMode = "None";

void OperationManager::Initialize(
	Input& input,
	TetMesh& tet_mesh,
	mat4f& modelMatrix,
	const int& window_width,
	const int& window_height,
	Collision* collisionSystem) {
	
	grasping.Initialize(modelMatrix, window_width, window_height);
	pressing.Initialize(modelMatrix, window_width, window_height);
	cutting.Initialize(modelMatrix, window_width, window_height, collisionSystem);

	input.BindKey(OperationManager::OPERATION_ACTION_NONE, GLFW_KEY_0);
	input.BindKey(OperationManager::OPERATION_ACTION_GRASPING, GLFW_KEY_1);
	input.BindKey(OperationManager::OPERATION_ACTION_PRESSING, GLFW_KEY_2);
	input.BindKey(OperationManager::OPERATION_ACTION_CUTTING, GLFW_KEY_3);
	// input.BindKey(OperationManager::OPERATION_ACTION_SUTURING, GLFW_KEY_4);
}


void OperationManager::ProcessOperation(const Input& input, Camera& camera, TetMesh& tet, ObjMesh& obj, bool& isUpdateObjMeshAndTetMesh) {
	if (input.IsActionTriggered(OPERATION_ACTION_GRASPING)) currentOperationMode = OPERATION_ACTION_GRASPING;
	else if (input.IsActionTriggered(OPERATION_ACTION_PRESSING)) currentOperationMode = OPERATION_ACTION_PRESSING;
	else if (input.IsActionTriggered(OPERATION_ACTION_CUTTING)) currentOperationMode = OPERATION_ACTION_CUTTING;
	// else if (input.IsActionTriggered(OPERATION_ACTION_SUTURING)) currentOperationMode = OPERATION_ACTION_SUTURING;
	else if (input.IsActionTriggered(OPERATION_ACTION_NONE)) currentOperationMode = OPERATION_ACTION_NONE;

	if (currentOperationMode == OPERATION_ACTION_GRASPING) grasping.HandelInput(input, tet, camera);
	else if (currentOperationMode == OPERATION_ACTION_PRESSING) pressing.HandelInput(input, tet, camera);
	else if (currentOperationMode == OPERATION_ACTION_CUTTING) cutting.HandleInput(input, tet, obj, camera, isUpdateObjMeshAndTetMesh);
	// else if (currentOperationMode == OPERATION_ACTION_SUTURING) std::cout << currentOperationMode << std::endl;

}