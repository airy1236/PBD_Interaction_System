#ifndef __CUTTING_H__
#define __CUTTING_H__

#include <unordered_map>
#include <unordered_set>
#include <list>

#include "../../common/common.h"
#include "../../common/transform.hpp"
#include "../../application/input.h"
#include "../../render/mesh.h"
#include "../../render/camera.h"
#include "../../render/cutting_plane.h"
#include "../../render/sphere.h"
#include "../ray_cast.hpp"

class Collision;

class Cutting {
	REFLECT_FRIEND
public:
	void Initialize(
		mat4f& modelMatrix,
		const int& window_width,
		const int& window_height,
		Collision* collisionSystem);

	void HandleInput(const Input& input, TetMesh& tet, ObjMesh& obj, Camera& camera, bool& isUpdateObjMeshAndTetMesh);

	bool IsCuttingPlaneCreated() { return isCuttingPlaneCreated; }
	CuttingPlane GetCuttingPlane() { return cutting_plane; }

	void EndCut();

private:
	Camera* camera_ = nullptr;
	TetMesh* tet_mesh = nullptr;
	ObjMesh* obj_mesh = nullptr;
	mat4f modelMatrix = mat4f::Zero();
	int window_width = 0;
	int window_height = 0;

	Collision* collision_system = nullptr;

	bool isCuttingPlaneCreated = false;
	bool isCutting = false;
	CuttingPlane cutting_plane;
	Ray mouse_ray;

	void DestroyCuttingPlane();


	/// <summary>
	/// obj mesh cutting parameters and functions
	/// </summary>
	enum class TriCutState {
		NONE,
		TWO_EDGE,
		ONE_FACE_ONE_EDGE
	};

	// cut information
	struct TriCutInfo {
		int triIndex = -1;                    // original triangle (obj_mesh->triangles)  index (i / 3)
		std::vector<int> origVerts;           // original triangle 3 vertices index (obj_mesh->vertices)
		int estate = 0;                       // edge state encode (AB = 4, BC = 2, CA = 1)
		std::vector<int> evIndices;           // the triangle edge intersection indices(obj_mesh->vertices)
		int fvIndex = -1;                     // the triangle face intersection index (none is -1)
		std::unordered_map<int, std::pair<int, int>> evSideIndices; // positive/negative side vertex index of edge intersection (key: edge code, value: {positive side index, negative side index})

		TriCutState cutState = TriCutState::NONE;
	};
	std::vector<TriCutInfo> triCutInfos;      // all triangles cutting information

	std::vector<vec3> faceIntersectionPoints;
	std::vector<vec3> edgeIntersectionPoints;
	int faceIntersectionCount = 0;
	int edgeIntersectionCount = 0;

	void ObjMeshCutting(Plane& plane, vec3& q0, vec3& q1, vec3& q2, vec3& q3);

	TriCutState AnalyzeTriangleCutState(
		vec3& t0, vec3& t1, vec3& t2, 
		Plane& plane, 
		vec3& q0, vec3& q1, vec3& q2, vec3& q3, 
		TriCutInfo& cutInfo);

	void CalculateTriangleFaceIntersections(
		vec3& t0, vec3& t1, vec3& t2, 
		Plane& plane,
		vec3& q0, vec3& q1, vec3& q2, vec3& q3, 
		TriCutInfo& cutInfo);
	
	void CalculateTriangleEdgeIntersections(
		vec3& t0, vec3& t1, vec3& t2, 
		Plane& plane,
		vec3& q0, vec3& q1, vec3& q2, vec3& q3, 
		TriCutInfo& cutInfo);

	void AddTriangleEdgeIntersection(
		vec3& start, vec3& end, 
		Plane& plane, 
		vec3& q0, vec3& q1, vec3& q2, vec3& q3, 
		TriCutInfo& cutInfo, 
		int edgeCode);

	void SubdivisionTwoEV(TriCutInfo& cutInfo, Plane& plane);
	void SubdivisionOneEVOneFV(TriCutInfo& cutInfo, Plane& plane);

	// triangle vertices merge
	std::unordered_map<VertexKey, int, VertexKeyHash> triVertexMap;
	int AddTriangleVertexWithMerge(const vec3& localPos, bool isOnCuttingPlane = false) {
		VertexKey key{ localPos, isOnCuttingPlane };

		// check if a vertex with the same name already exists
		auto it = triVertexMap.find(key);
		if (it != triVertexMap.end()) {
			return it->second; // return the index of an existing vertex
		}

		// add new vertex
		obj_mesh->vertices.emplace_back(localPos);
		int newIndex = obj_mesh->vertices.size() - 1;
		triVertexMap[key] = newIndex;
		
		return newIndex;
	}

	/// <summary>
	/// cutting plane edge and hole detection parameters and functions
	/// </summary>
	struct CutLoop {
		std::vector<int> vertexIndices;
		vec3 planeNormal;                
	};
	std::unordered_set<int> cutGeneratedVertices;

	std::map<std::pair<int, int>, int> BuildEdgeTable();

	void BuildLoopsFromBoundaryEdges(
		const std::vector<std::pair<int, int>>& boundaryEdges,
		Plane& plane,
		std::vector<CutLoop>& cutLoops);

	void EnsureLoopDirection(CutLoop& loop);

	bool IsFaceVertex(int idx);

	std::vector<CutLoop> FindCutLoops(Plane& plane);



	/// <summary>
	/// tet mesh cutting parameters and functions
	/// </summary>
	enum class TetCutState {
		NONE,
		THREE_EDGE,
		FOUR_EDGE,
		ONE_EDGE_TWO_FACE,
		TWO_EDGE_TWO_FACE,
		THREE_EDGE_TWO_FACE
	};

	struct TetCutInfo {
		int tetIndex = -1;                    // original tetrahedron (tet_mesh->position) index
		std::vector<int> origVerts;           // original tetrahedron 4 vertices index (tet_mesh->position)
		int estate = 0;                       
		std::vector<int> evIndices;           
		int fstate = 0;               
		std::vector<int> fvIndices;
		std::unordered_map<int, std::pair<int, int>> evSideIndices;

		TetCutState cutState = TetCutState::NONE;
	};
	std::vector<TetCutInfo> tetCutInfos;

	void TetMeshCutting(Plane& plane, vec3& q0, vec3& q1, vec3& q2, vec3& q3);

	TetCutState AnalyzeTetrahedronCutState(
		vec3& t0, vec3& t1, vec3& t2, vec3& t3, Plane& plane,
		vec3& q0, vec3& q1, vec3& q2, vec3& q3,
		TetCutInfo& cutInfo);

	void CalculateTetrahedronFaceIntersections(
		vec3& t0, vec3& t1, vec3& t2, vec3& t3,
		Plane& plane,
		vec3& q0, vec3& q1, vec3& q2, vec3& q3,
		TetCutInfo& cutInfo);

	void CalculateTetrahedronEdgeIntersections(
		vec3& t0, vec3& t1, vec3& t2, vec3& t3,
		Plane& plane,
		vec3& q0, vec3& q1, vec3& q2, vec3& q3,
		TetCutInfo& cutInfo);

	void AddTetrahedronEdgeIntersection(
		vec3& start, vec3& end,
		Plane& plane,
		vec3& q0, vec3& q1, vec3& q2, vec3& q3,
		TetCutInfo& cutInfo,
		int edgeCode);

	void SubdivisionThreeEV(TetCutInfo& cutInfo, Plane& plane);
	void SubdivisionFourEV(TetCutInfo& cutInfo, Plane& plane);
	void SubdivisionOneEVTwoFV(TetCutInfo& cutInfo, Plane& plane);
	void SubdivisionTwoEVTwoFV(TetCutInfo& cutInfo, Plane& plane);
	void SubdivisionThreeEVTwoFV(TetCutInfo& cutInfo, Plane& plane);


	// tetrahehdron vertices merge
	std::unordered_map<VertexKey, int, VertexKeyHash> tetVertexMap;
	int AddTetrahehdronVertexWithMerge(const vec3& localPos, bool isOnCuttingPlane = false) {
		VertexKey key{ localPos, isOnCuttingPlane };

		// check if a vertex with the same name already exists
		auto it = tetVertexMap.find(key);
		if (it != tetVertexMap.end()) {
			return it->second; // return the index of an existing vertex
		}
		
		// add new vertex
		tet_mesh->positions.emplace_back(localPos);
		int newIndex = tet_mesh->positions.size() - 1;
		tetVertexMap[key] = newIndex;
		
		return newIndex;
	}

	void ReBuildTetrahehdronMesh();


	bool IsPointInQuad(const vec3& point, const vec3& q0, const vec3& q1, const vec3& q2, const vec3& q3);
	bool IsPointInTriangle(const vec3& point, const vec3& t0, const vec3& t1, const vec3& t2);


	
	// debug
	// Sphere* sphere_point = nullptr;
	// std::vector<Sphere::DrawParams> facePoints;
	// std::vector<Sphere::DrawParams> edgePoints;

	/*bool SaveVerticesToTXT(
		const std::vector<int> inices,
		const std::vector<vec3>& vertices,
		const std::string& objFilePath,
		int precision = 12
	) {
		std::string txtFilePath = objFilePath;

		std::ofstream txtFile(txtFilePath);
		if (!txtFile.is_open()) {
			std::cerr << "[Error] fial to open the file" << txtFilePath << std::endl;
			return false;
		}

		try {
			txtFile.precision(precision);
			txtFile << std::fixed;

			txtFile << "# Vertices TXT File with Original Indices" << std::endl;
			txtFile << "# Format: v x y z i original_index" << std::endl;
			txtFile << "# Total Vertices: " << vertices.size() << std::endl;

			bool hasInputIndices = !inices.empty() && (inices.size() == vertices.size());
			if (hasInputIndices) {
				txtFile << "# Using provided original indices" << std::endl;
			}
			else {
				txtFile << "# Using sequential indices (input indices not provided or size mismatch)" << std::endl;
			}
			txtFile << std::endl;

			txtFile << "# Vertices with original indices (v x y z i index)" << std::endl;
			for (size_t i = 0; i < vertices.size(); ++i) {
				const vec3& v = vertices[i];

				txtFile << "v "
					<< std::setw(precision + 7) << v.x() << " " 
					<< std::setw(precision + 7) << v.y() << " "
					<< std::setw(precision + 7) << v.z();

				int originalIndex;
				if (hasInputIndices) {
					originalIndex = inices[i];
				}
				else {
					originalIndex = static_cast<int>(i);
				}

				txtFile << " i " << originalIndex << std::endl;
			}

			txtFile.close();
			std::cout << "[Success] Vertices saved to: " << txtFilePath
				<< " (" << vertices.size() << " vertices)" << std::endl;
			return true;
		}
		catch (const std::exception& e) {
			txtFile.close();
			std::cerr << "[Error] Save vertices failed: " << e.what() << std::endl;
			return false;
		}
	}*/






	std::string instructions = "instructions";

};

REFLECT_BEGIN(Cutting)
	REFLECT_FIELD(instructions, Reflection::Meta::Tooltip("With the mouse within the viewport area, press the number 3 key, then press the C key to create a cutting plane, and finally, click the left mouse button to perform the cutting."))


	REFLECT_FIELD(isCuttingPlaneCreated, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(isCutting, Reflection::Meta::ReadOnly())

	REFLECT_FIELD(cutting_plane)
	//REFLECT_FIELD(modelMatrix, Reflection::Meta::ReadOnly())

	REFLECT_FIELD(faceIntersectionCount, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(edgeIntersectionCount, Reflection::Meta::ReadOnly())

	REFLECT_FIELD(faceIntersectionPoints, Reflection::Meta::ReadOnly())
	REFLECT_FIELD(edgeIntersectionPoints, Reflection::Meta::ReadOnly())
REFLECT_END()

#endif

// edge encode: AB(32) AC(16) AD(8) BC(4) BD(2) CD(1)
// face encode: ABC(8) ABD(4) ACD(2) BCD(1) 