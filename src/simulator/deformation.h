#ifndef __DEFORMATION_H__
#define __DEFORMATION_H__

#include "../common/common.h"
#include "../common/transform.hpp"
#include "../render/mesh.h"
#include "../render/shader.h"
#include "collision.h"
#include "operations/operation_manager.h"

// Based on PBD(position based dynamics)
class Deformation {
	REFLECT_FRIEND
public:
	void Initialize(ObjMesh& obj, TetMesh& tet, Input& input, mat4f& modelMatrix, const int& window_width, const int window_height);
	void Update(ObjMesh& obj, TetMesh& tet, mat4f& worldMatrix, Input& input, Camera& camera);
	void Destroy();


	void SetDeformationParameters(vec3 gravity = vec3(0.0, -9.8, 0.0), 
		float timeStep = 0.02f, real dampingFactor = 0.01, int iterations = 5,
		float stretchStiffness = 1.0f,
		float volumeStiffness = 1.0f,
		float energyStiffness = 1.0f) {
		this->gravity = gravity;
		this->time_step = timeStep;
		this->dampingFactor = dampingFactor;
		this->iterations = iterations;
		this->stretchStiffness = stretchStiffness;
		this->volumeStiffness = volumeStiffness;
		this->energyStiffness = energyStiffness;
	}
	void SetCollisionParameters(
		float boundsSize, 
		float response, 
		float radius,
		bool enableFriction = true,
		float staticFric = 0.5f,
		float dynamicFric = 0.3f,
		float groundStrength = 0.8f) {
		
		collisionSystem.SetBoundsSize(boundsSize);
		collisionSystem.SetCollisionResponse(response);
		collisionSystem.SetCollisionRadius(radius);
		collisionSystem.SetFrictionParameters(staticFric, dynamicFric,
			groundStrength, enableFriction);
	}


	bool IsCuttingPlaneCreated() { return operationManager.IsCuttingPlaneCreated(); }
	CuttingPlane GetCuttingPlane() { return operationManager.GetCuttingPlane(); }


	Deformation(const Deformation&) = delete;
	Deformation& operator=(const Deformation&) = delete;
	Deformation() {};
	~Deformation() {};

private:
	ObjMesh* obj_mesh = nullptr;
	TetMesh* tet_mesh = nullptr;

	SoftBodyMeshData soft_body_mesh_data;

	vec3 gravity = vec3(0.0, -9.8, 0.0);
	float time_step = 0.02f;
	real dampingFactor = 0.1;
	int iterations = 5;

	// PBD
	float stretchStiffness = 1.0f;
	float volumeStiffness = 1.0f;
	float energyStiffness = 1.0f;

	Collision collisionSystem;
	OperationManager operationManager;


	std::vector<vec3> new_vertices;
	// initialize functions
	SoftBodyMeshData InitObjMeshAndTetMesh(ObjMesh& obj, TetMesh& tet);
	bool isUpdateObjMeshAndTetMesh = false;
	bool isPhysicsFrame = true;
	bool needInitMeshNextFrame = false;

	// bool useXPBD = true;

	// update functions
	void VelociticesPredict();
	void Damping();
	void PositionPredict();
	
	void SolveConstraints(mat4f& modelMatrix);
	// PBD constraints
	void PBDStretchConstraints();
	void PBDVolumeConstraints();
	void PBDEnergyConstraints();

    
	void UpdateVelociticesAndPositions();

	void UpdateSoftBodyMesh();

	// compute mesh components
	void ComputeTetComponents(const TetMesh& tet, std::vector<int>& tetCompIds, int& numTetComps);
	void ComputeObjComponents(const ObjMesh& obj, std::vector<int>& objCompIds, int& numObjComps);

	// refine bindings by topology
	void RefineBindingsByTopology(const ObjMesh& obj, const TetMesh& tet,
		const std::vector<TetShapeData>& precomputedTets,
		SoftBodyMeshData& sbmd);



	// XPBD
	//float stretchCompliance = 0.000001;
	//float volumeCompliance = 10.0;
	//float energyCompliance = 0.01;
	// XPBD constraints
	//void XPBDStretchConstraints();
	//void XPBDVolumeConstraints();
	//void XPBDEnergyConstraints();

};

// reflection register
REFLECT_BEGIN(Deformation)
	REFLECT_FIELD(gravity, Reflection::Meta::Tooltip("Gravity force vector"))
	REFLECT_FIELD(time_step, Reflection::Meta::Range(0.001f, 0.1f), Reflection::Meta::Tooltip("Simulation delta time"))
	REFLECT_FIELD(dampingFactor, Reflection::Meta::Range(0.0f, 1.0f), Reflection::Meta::Tooltip("Velocity damping"))
	REFLECT_FIELD(iterations, Reflection::Meta::Range(1.0f, 100.0f), Reflection::Meta::Tooltip("Solver iterations"))

	REFLECT_FIELD(stretchStiffness, Reflection::Meta::Range(0.0f, 1.0f))
	REFLECT_FIELD(volumeStiffness, Reflection::Meta::Range(0.0f, 1.0f))
	REFLECT_FIELD(energyStiffness, Reflection::Meta::Range(0.0f, 1.0f))

	REFLECT_FIELD(operationManager)
	//REFLECT_FIELD(collisionSystem)


//REFLECT_METHOD(SetDeformationParameters)
//REFLECT_METHOD(SetCollisionParameters)

//REFLECT_METHOD(VelociticesPredict)
//REFLECT_METHOD(Damping)
//REFLECT_METHOD(PositionPredict)
//REFLECT_METHOD(SolveConstraints)
//REFLECT_METHOD(PBDStretchConstraints)
//REFLECT_METHOD(PBDVolumeConstraints)
//REFLECT_METHOD(PBDEnergyConstraints)
//REFLECT_METHOD(UpdateVelociticesAndPositions)
//REFLECT_METHOD(UpdateSoftBodyMesh)

REFLECT_END()


#endif