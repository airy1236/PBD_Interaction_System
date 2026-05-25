#include "deformation.h"

#include <queue>

#include <omp.h>

#include "voxel_grid.hpp"

void Deformation::Initialize(ObjMesh& obj, TetMesh& tet, Input& input, mat4f& modelMatrix, const int& window_width, const int window_height) {
	obj_mesh = &obj;
	tet_mesh = &tet;

	// LOG_START_TIMER();
	soft_body_mesh_data = InitObjMeshAndTetMesh(*obj_mesh, *tet_mesh);
	new_vertices.resize(soft_body_mesh_data.obj_mesh.vertices.size());
	UpdateSoftBodyMesh();
	// LOG_END_TIMER();

	// register soft body
	collisionSystem.RegisterSoftBody(tet_mesh);


	// initialize operation manager
	operationManager.Initialize(input, tet, modelMatrix, window_width, window_height, &collisionSystem);
}



void Deformation::Update(ObjMesh& obj, TetMesh& tet, mat4f& modelMatrix, Input& input, Camera& camera) {
	// LOG_START_TIMER();
	
	// process operations
	input.VRButtonEvent(operationManager); // for VR
	operationManager.ProcessOperation(input, camera, *tet_mesh, *obj_mesh, isUpdateObjMeshAndTetMesh);
	// in scenarios with a large amount of data, it is better to distribute the load across two frames
	if (isUpdateObjMeshAndTetMesh) {
		isPhysicsFrame = false;
		needInitMeshNextFrame = true;

		isUpdateObjMeshAndTetMesh = false;
	}

	if (isPhysicsFrame) {
		// LOG_START_TIMER();
		if (needInitMeshNextFrame) {
			
			soft_body_mesh_data = InitObjMeshAndTetMesh(*obj_mesh, *tet_mesh);

			new_vertices.resize(soft_body_mesh_data.obj_mesh.vertices.size());
		}
		// LOG_END_TIMER();


		VelociticesPredict();

		Damping();

		PositionPredict();

		SolveConstraints(modelMatrix);


		// LOG_START_TIMER();
		// collision
		collisionSystem.ResolveCollisions(*tet_mesh, modelMatrix, time_step);
		// LOG_END_TIMER();


		UpdateVelociticesAndPositions();

		UpdateSoftBodyMesh();
	}


	isPhysicsFrame = true;

	obj = std::move(*obj_mesh);
	tet = std::move(*tet_mesh);
	
	// LOG_END_TIMER();
}

void Deformation::Destroy() {
	collisionSystem.UnregisterSoftBody(tet_mesh);
}

SoftBodyMeshData Deformation::InitObjMeshAndTetMesh(ObjMesh& obj, TetMesh& tet) {
	SoftBodyMeshData sbmd;
	sbmd.obj_mesh = *obj_mesh;

	size_t numVerts = obj_mesh->vertices.size();
	size_t numTets = tet_mesh->tetrahedrons.size();

	sbmd.barycentric.resize(numVerts);

	// precompute tethedrons data
	std::vector<TetShapeData> precomputedTets(numTets);

	#pragma omp parallel for
	for (int i = 0; i < static_cast<int>(numTets); ++i) {
		const int4& tIndices = tet_mesh->tetrahedrons[i];
		const vec3& p0 = tet_mesh->positions[tIndices.x()];
		const vec3& p1 = tet_mesh->positions[tIndices.y()];
		const vec3& p2 = tet_mesh->positions[tIndices.z()];
		const vec3& p3 = tet_mesh->positions[tIndices.w()];

		mat3 basis;
		basis.col(0) = p1 - p0;
		basis.col(1) = p2 - p0;
		basis.col(2) = p3 - p0;

		TetShapeData& data = precomputedTets[i];
		data.index = i;
		data.origin = p0;

		if (std::abs(basis.determinant()) > EPSILON) {
			data.invBasis = basis.inverse();
		}
		else {
			data.invBasis.setZero();
		}

		data.minB = p0.cwiseMin(p1).cwiseMin(p2).cwiseMin(p3);
		data.maxB = p0.cwiseMax(p1).cwiseMax(p2).cwiseMax(p3);
	}

	// build accelerate struecture
	VoxelGrid grid;
	// int dim = FastCubicRoot(numTets);
	int dim = std::pow(numTets, 1.0 / 3.0);
	grid.Initialize(precomputedTets, dim);

	// check if there is data from the previous frame for warm start
	const std::vector<BarycentricData>& previousBarycentric = this->soft_body_mesh_data.barycentric;
	bool hasPreviousData = (previousBarycentric.size() == numVerts);

	// Round 1: Standard Binding Computation (Walking + Grid)
	#pragma omp parallel for
	for (int i = 0; i < static_cast<int>(numVerts); ++i) {
		const vec3& pt = obj.vertices[i];
		BarycentricData bd;
		bool foundInside = false;

		// Walking Search (based on adjacency data)
		if (hasPreviousData) {
			int currentTetIdx = previousBarycentric[i].tetIndex;
			if (currentTetIdx >= 0 && currentTetIdx < static_cast<int>(numTets)) {
				int steps = 0;
				while (steps < 20) { // step limit
					const TetShapeData& tetData = precomputedTets[currentTetIdx];
					vec3 uvw = tetData.invBasis * (pt - tetData.origin);
					real u = uvw.x(), v = uvw.y(), w = uvw.z();
					real w0 = 1.0 - u - v - w;

					const real TOL = -1e-4;
					if (u >= TOL && v >= TOL && w >= TOL && w0 >= TOL) {
						bd.tetIndex = currentTetIdx;
						bd.vertexIndices = tet_mesh->tetrahedrons[currentTetIdx];
						bd.weights = vec4(w0, u, v, w);
						real sum = bd.weights.sum();
						if (std::abs(sum - 1.0) > 1e-6) bd.weights /= sum;
						foundInside = true;
						break;
					}

					// search for the direction of the descending gradient
					real minVal = std::min({ w0, u, v, w });
					int nextFace = -1;
					if (minVal == w) nextFace = 0; // Face 0 (p0, p1, p2) faces p3(w)
					else if (minVal == u) nextFace = 1;
					else if (minVal == v) nextFace = 2;
					else nextFace = 3;

					int nextTet = tet_mesh->adjacency[currentTetIdx][nextFace].neighborTet;
					if (nextTet == -1) break; // boundary 
					currentTetIdx = nextTet;
					steps++;
				}
			}
		}

		// Voxel Grid (global search)
		if (!foundInside) {
			int3 cellIdx = grid.GetCellIndex(pt);
			int gridIdx = grid.GetFlattenIndex(cellIdx.x(), cellIdx.y(), cellIdx.z());

			for (int tetIdx : grid.cells[gridIdx]) {
				const TetShapeData& tetData = precomputedTets[tetIdx];
				// AABB check
				if (pt.x() < tetData.minB.x() - EPSILON || pt.x() > tetData.maxB.x() + EPSILON ||
					pt.y() < tetData.minB.y() - EPSILON || pt.y() > tetData.maxB.y() + EPSILON ||
					pt.z() < tetData.minB.z() - EPSILON || pt.z() > tetData.maxB.z() + EPSILON) continue;

				vec3 uvw = tetData.invBasis * (pt - tetData.origin);
				real u = uvw.x(), v = uvw.y(), w = uvw.z();
				real w0 = 1.0 - u - v - w;

				if (u >= -1e-5 && v >= -1e-5 && w >= -1e-5 && w0 >= -1e-5) {
					bd.tetIndex = tetIdx;
					bd.vertexIndices = tet_mesh->tetrahedrons[tetIdx];
					bd.weights = vec4(w0, u, v, w);
					real sum = bd.weights.sum();
					if (std::abs(sum - 1.0) > 1e-6) bd.weights /= sum;
					foundInside = true;
					break;
				}
			}
		}

		// Global Best Match (if none of them work)
		if (!foundInside) {
			real bestMinWeight = -1e9;
			int bestTetIndex = 0;
			vec4 bestW = vec4(0.25, 0.25, 0.25, 0.25);

			for (int k = 0; k < numTets; ++k) {
				const TetShapeData& tetData = precomputedTets[k];
				if ((pt - (tetData.minB + tetData.maxB) * 0.5).squaredNorm() > (tetData.maxB - tetData.minB).squaredNorm()) continue;

				vec3 uvw = tetData.invBasis * (pt - tetData.origin);
				real minW = std::min({ (real)1.0 - uvw.sum(), uvw.x(), uvw.y(), uvw.z() });

				if (minW > bestMinWeight) {
					bestMinWeight = minW;
					bestTetIndex = k;
					bestW = vec4(1.0 - uvw.sum(), uvw.x(), uvw.y(), uvw.z());
				}
			}
			bd.tetIndex = bestTetIndex;
			bd.vertexIndices = tet_mesh->tetrahedrons[bestTetIndex];
			bd.weights = bestW.cwiseMax(0.0);
			if (bd.weights.sum() > EPSILON) bd.weights /= bd.weights.sum();
		}

		sbmd.barycentric[i] = bd;
	}

	// Round 2: Topology-based correction
	RefineBindingsByTopology(obj, tet, precomputedTets, sbmd);

	needInitMeshNextFrame = false;

	return sbmd;
}


void Deformation::VelociticesPredict() {
	#pragma omp parallel for
	for (int i = 0; i < tet_mesh->positions.size(); ++i) {
		if (operationManager.IsBeingOperated(i)) continue;
		tet_mesh->velocities[i] += (tet_mesh->forces[i] + gravity) * tet_mesh->invMass * time_step;
		tet_mesh->forces[i] = vec3::Zero();
	}

}

void Deformation::Damping() {
	real m_sum = 0.0;
	vec3 x_cm = vec3::Zero();
	vec3 v_cm = vec3::Zero();
	for (int i = 0; i < tet_mesh->positions.size(); ++i) {
		if (operationManager.IsBeingOperated(i)) continue;

		m_sum += tet_mesh->mass;
		x_cm += tet_mesh->positions[i] * tet_mesh->mass;
		v_cm += tet_mesh->velocities[i] * tet_mesh->mass;
	}
	x_cm /= m_sum;
	v_cm /= m_sum;

	vec3 L = vec3::Zero();
	mat4 I = mat4::Zero();
	std::vector<vec3> r(tet_mesh->positions.size());
	for (int i = 0; i < tet_mesh->positions.size(); ++i) {
		if (operationManager.IsBeingOperated(i)) continue;

		r[i] = tet_mesh->positions[i] - x_cm;
		L += r[i].cross(tet_mesh->velocities[i] * tet_mesh->mass);
		mat4 rIMat = mat4::Zero();
		rIMat.row(0) = vec4(0, -r[i].z(), r[i].y(), 0);
		rIMat.row(1) = vec4(r[i].z(), 0, -r[i].x(), 0);
		rIMat.row(2) = vec4(-r[i].y(), r[i].x(), 0, 0);
		rIMat.row(3) = vec4(0, 0, 0, 0);

		mat4 A = rIMat * rIMat.transpose();
		A.row(0) = vec4(A.row(0) * tet_mesh->mass);
		A.row(1) = vec4(A.row(1) * tet_mesh->mass);
		A.row(2) = vec4(A.row(2) * tet_mesh->mass);
		A.row(3) = vec4(A.row(3) * tet_mesh->mass);

		I += A;
	}

	I.col(3)[3] = 1;
	mat3 IM3x3 = I.block<3, 3>(0, 0);

	vec3 W = IM3x3.inverse() * L;
	W *= 0.001;
	#pragma omp parallel for
	for (int i = 0; i < tet_mesh->positions.size(); ++i) {
		if (operationManager.IsBeingOperated(i)) continue;

		vec3 temp = v_cm + W.cross(r[i]) - tet_mesh->velocities[i];
		tet_mesh->velocities[i] += temp * dampingFactor;
	}

}

void Deformation::PositionPredict() {
	#pragma omp parallel for
	for (int i = 0; i < tet_mesh->positions.size(); ++i) {
		if (operationManager.IsBeingOperated(i)) continue;

		tet_mesh->prePositions[i] = tet_mesh->positions[i] + tet_mesh->velocities[i] * time_step;
	}

}

void Deformation::SolveConstraints(mat4f& modelMatrix) {
	// for XPBD
	//std::fill(tet_mesh->edgeLambdas.begin(), tet_mesh->edgeLambdas.end(), 0.0);
	//std::fill(tet_mesh->volLambdas.begin(), tet_mesh->volLambdas.end(), 0.0);
	//std::fill(tet_mesh->energyLambdas.begin(), tet_mesh->energyLambdas.end(), 0.0);

	// dynamic iterations
	int counter = 0;
	real maxError = 1e-8;
	for (int i = 0; i < iterations; ++i) {
		real currentError = 0.0f;

		#pragma omp parallel for reduction(+:currentError)
		for (int j = 0; j < tet_mesh->edges.size(); j++) {
			// calculate error
			vec3 p0 = tet_mesh->prePositions[tet_mesh->edges[j].x()];
			vec3 p1 = tet_mesh->prePositions[tet_mesh->edges[j].y()];
			currentError += std::abs((p1 - p0).norm() - tet_mesh->distances[j]);
		}

		if (currentError < maxError * tet_mesh->edges.size()) {
			break;
		}

		// PBD solve constraints
		if (counter == 0) PBDStretchConstraints();
		if (counter == 1) PBDVolumeConstraints();
		if (counter == 2) PBDEnergyConstraints();


		// XPBD solve constraints
		//XPBDStretchConstraints();
		//XPBDVolumeConstraints();
		//XPBDEnergyConstraints();


		counter = (counter + 1) % 3;
	}

}
/// <summary>
/// constraints
/// </summary>
void Deformation::PBDStretchConstraints() {
	#pragma omp parallel for schedule(static)
	for (int i = 0; i < tet_mesh->edges.size(); i++)
	{
		int2 edge = tet_mesh->edges[i];

		// ignore the vertices that are being operated
		//if (operationManager.IsBeingOperated(edge.x())) continue;
		//if (operationManager.IsBeingOperated(edge.y())) continue;

		vec3 p0 = tet_mesh->prePositions[edge.x()];
		vec3 p1 = tet_mesh->prePositions[edge.y()];

		vec3 n = p1 - p0;
		real currentDistance = n.norm();

		if (currentDistance < 1e-7f) continue;

		n /= currentDistance;

		const real invMassSum = tet_mesh->invMass + tet_mesh->invMass;
		const real delta = (currentDistance - tet_mesh->distances[i]) * stretchStiffness / invMassSum;

		vec3 delta0 = n * delta * tet_mesh->invMass;
		vec3 delta1 = -n * delta * tet_mesh->invMass;

		#pragma omp atomic update
		tet_mesh->prePositions[edge.x()].x() += delta0.x();
		#pragma omp atomic update
		tet_mesh->prePositions[edge.x()].y() += delta0.y();
		#pragma omp atomic update
		tet_mesh->prePositions[edge.x()].z() += delta0.z();

		#pragma omp atomic update
		tet_mesh->prePositions[edge.y()].x() += delta1.x();
		#pragma omp atomic update
		tet_mesh->prePositions[edge.y()].y() += delta1.y();
		#pragma omp atomic update
		tet_mesh->prePositions[edge.y()].z() += delta1.z();
	}
}
void Deformation::PBDVolumeConstraints() {
	#pragma omp parallel for schedule(static)
	for (int i = 0; i < tet_mesh->tetrahedrons.size(); i++)
	{
		int4 tet = tet_mesh->tetrahedrons[i];

		// ignore the vertices that are being operated
		//if (operationManager.IsBeingOperated(tet.x())) continue;
		//if (operationManager.IsBeingOperated(tet.y())) continue;
		//if (operationManager.IsBeingOperated(tet.z())) continue;
		//if (operationManager.IsBeingOperated(tet.w())) continue;

		vec3 p0 = tet_mesh->prePositions[tet.x()];
		vec3 p1 = tet_mesh->prePositions[tet.y()];
		vec3 p2 = tet_mesh->prePositions[tet.z()];
		vec3 p3 = tet_mesh->prePositions[tet.w()];

		vec3 v0 = p1 - p0;
		vec3 v1 = p2 - p0;
		vec3 v2 = p3 - p0;
		real currentVolume = std::abs(v0.dot(v1.cross(v2))) / 6.0f;

		vec3 grad0 = (p3 - p1).cross(p2 - p1);
		vec3 grad1 = (p2 - p0).cross(p3 - p0);
		vec3 grad2 = (p3 - p0).cross(p1 - p0);
		vec3 grad3 = (p1 - p0).cross(p2 - p0);

		const real invMass = tet_mesh->invMass;
		const real denom = invMass * (grad0.squaredNorm() + grad1.squaredNorm() + grad2.squaredNorm() + grad3.squaredNorm());
		if (denom < 1e-7f) continue;

		real lambda = -(currentVolume - tet_mesh->volumes[i]) / denom;
		lambda *= volumeStiffness;

		vec3 delta0 = tet_mesh->invMass * lambda * grad0;
		vec3 delta1 = tet_mesh->invMass * lambda * grad1;
		vec3 delta2 = tet_mesh->invMass * lambda * grad2;
		vec3 delta3 = tet_mesh->invMass * lambda * grad3;

		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].x() += delta0.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].y() += delta0.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].z() += delta0.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].x() += delta1.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].y() += delta1.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].z() += delta1.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].x() += delta2.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].y() += delta2.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].z() += delta2.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].x() += delta3.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].y() += delta3.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].z() += delta3.z();
	}
}
void Deformation::PBDEnergyConstraints() {
	#pragma omp parallel for
	for (int i = 0; i < tet_mesh->tetrahedrons.size(); i++) {
		int4 tet = tet_mesh->tetrahedrons[i];

		//// ignore the vertices that are being operated
		//if (operationManager.IsBeingOperated(tet.x())) continue;
		//if (operationManager.IsBeingOperated(tet.y())) continue;
		//if (operationManager.IsBeingOperated(tet.z())) continue;
		//if (operationManager.IsBeingOperated(tet.w())) continue;

		vec3 p1 = tet_mesh->prePositions[tet.x()];
		vec3 p2 = tet_mesh->prePositions[tet.y()];
		vec3 p3 = tet_mesh->prePositions[tet.z()];
		vec3 p4 = tet_mesh->prePositions[tet.w()];

		// calculate current barycentric position
		vec3 p0 = (p1 + p2 + p3 + p4) / 4.0;

		// get orignal distance (d_i)
		vec4 initialDistances = tet_mesh->centerDistances[i];
		real d1 = initialDistances.x();
		real d2 = initialDistances.y();
		real d3 = initialDistances.z();
		real d4 = initialDistances.w();

		// calculate current distance
		real dist1 = (p1 - p0).norm();
		real dist2 = (p2 - p0).norm();
		real dist3 = (p3 - p0).norm();
		real dist4 = (p4 - p0).norm();

		// calculate constraint value
		real C_energy = 0.5f * (
			(dist1 - d1) * (dist1 - d1) +
			(dist2 - d2) * (dist2 - d2) +
			(dist3 - d3) * (dist3 - d3) +
			(dist4 - d4) * (dist4 - d4));

		// calculate weight sum
		real sumW = 4.0 * tet_mesh->invMass;

		// calculate every vertices delta
		vec3 dir1 = (dist1 > 1e-7f) ? (p1 - p0).normalized() : vec3::Zero();
		vec3 dir2 = (dist2 > 1e-7f) ? (p2 - p0).normalized() : vec3::Zero();
		vec3 dir3 = (dist3 > 1e-7f) ? (p3 - p0).normalized() : vec3::Zero();
		vec3 dir4 = (dist4 > 1e-7f) ? (p4 - p0).normalized() : vec3::Zero();

		vec3 delta1 = -(tet_mesh->invMass * C_energy / sumW) * dir1 * energyStiffness;
		vec3 delta2 = -(tet_mesh->invMass * C_energy / sumW) * dir2 * energyStiffness;
		vec3 delta3 = -(tet_mesh->invMass * C_energy / sumW) * dir3 * energyStiffness;
		vec3 delta4 = -(tet_mesh->invMass * C_energy / sumW) * dir4 * energyStiffness; ;

		// apply position delta
		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].x() += delta1.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].y() += delta1.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].z() += delta1.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].x() += delta2.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].y() += delta2.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].z() += delta2.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].x() += delta3.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].y() += delta3.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].z() += delta3.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].x() += delta4.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].y() += delta4.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].z() += delta4.z();
	}
}

void Deformation::UpdateVelociticesAndPositions() {
	#pragma omp parallel for
	for (int i = 0; i < tet_mesh->positions.size(); ++i) {
		if (operationManager.IsBeingOperated(i)) continue;

		tet_mesh->velocities[i] = (tet_mesh->prePositions[i] - tet_mesh->positions[i]) / time_step;
		tet_mesh->positions[i] = tet_mesh->prePositions[i];
	}

}




void Deformation::UpdateSoftBodyMesh() {	
	#pragma omp parallel for
	for (int i = 0; i < soft_body_mesh_data.obj_mesh.vertices.size(); ++i) {
		BarycentricData data = soft_body_mesh_data.barycentric[i];
		
		vec3 p0 = tet_mesh->positions[data.vertexIndices.x()];
		vec3 p1 = tet_mesh->positions[data.vertexIndices.y()];
		vec3 p2 = tet_mesh->positions[data.vertexIndices.z()];
		vec3 p3 = tet_mesh->positions[data.vertexIndices.w()];

		new_vertices[i] =
			p0 * data.weights.x() + p1 * data.weights.y() + p2 * data.weights.z() + p3 * data.weights.w();
	}

	soft_body_mesh_data.obj_mesh.vertices.swap(new_vertices);
	soft_body_mesh_data.obj_mesh.RecalculateNormals();
	// soft_body_mesh_data.obj_mesh.CalculateBounds();

	obj_mesh = std::move(&soft_body_mesh_data.obj_mesh);

}



void Deformation::ComputeTetComponents(const TetMesh& tet, std::vector<int>& tetCompIds, int& numTetComps) {
	int numTets = tet.tetrahedrons.size();
	tetCompIds.assign(numTets, -1);
	numTetComps = 0;

	for (int i = 0; i < numTets; ++i) {
		if (tetCompIds[i] != -1) continue;

		// start a new connected component BFS
		int currentId = numTetComps++;
		std::queue<int> q;
		q.push(i);
		tetCompIds[i] = currentId;

		while (!q.empty()) {
			int curr = q.front();
			q.pop();

			// for each 4 neighbors
			for (int f = 0; f < 4; ++f) {
				int neighbor = tet.adjacency[curr][f].neighborTet;
				if (neighbor != -1 && tetCompIds[neighbor] == -1) {
					tetCompIds[neighbor] = currentId;
					q.push(neighbor);
				}
			}
		
		}

	}

}
void Deformation::ComputeObjComponents(const ObjMesh& obj, std::vector<int>& objCompIds, int& numObjComps) {
	int numVerts = obj.vertices.size();
	objCompIds.assign(numVerts, -1);
	numObjComps = 0;

	// construct the adjacency list (vertex -> neighbors) of obj mesh
	std::vector<std::vector<int>> vertAdjacency(numVerts);
	for (size_t i = 0; i < obj.triangles.size(); i += 3) {
		int v0 = obj.triangles[i + 0];
		int v1 = obj.triangles[i + 1];
		int v2 = obj.triangles[i + 2];

		vertAdjacency[v0].emplace_back(v1); vertAdjacency[v0].emplace_back(v2);
		vertAdjacency[v1].emplace_back(v0); vertAdjacency[v1].emplace_back(v2);
		vertAdjacency[v2].emplace_back(v0); vertAdjacency[v2].emplace_back(v1);
	}

	for (int i = 0; i < numVerts; ++i) {
		if (objCompIds[i] != -1) continue;

		int currentId = numObjComps++;
		std::queue<int> q;
		q.push(i);
		objCompIds[i] = currentId;

		while (!q.empty()) {
			int curr = q.front();
			q.pop();

			for (int neighbor : vertAdjacency[curr]) {
				if (objCompIds[neighbor] == -1) {
					objCompIds[neighbor] = currentId;
					q.push(neighbor);
				}
			}
		
		}
	
	}

}

// binding correction based on topological consistency
void Deformation::RefineBindingsByTopology(const ObjMesh& obj, const TetMesh& tet,
	const std::vector<TetShapeData>& precomputedTets,
	SoftBodyMeshData& sbmd) {
	// compute connected components
	std::vector<int> tetCompIds;
	int numTetComps = 0;
	ComputeTetComponents(tet, tetCompIds, numTetComps);

	std::vector<int> objCompIds;
	int numObjComps = 0;
	ComputeObjComponents(obj, objCompIds, numObjComps);

	// if there is only one component, no correction is needed
	if (numTetComps <= 1 && numObjComps <= 1) return;

	// voting mechanism: determining which Tet Component each Obj Component should belong to
	// map: ObjCompID -> (map: TetCompID -> Count)
	std::vector<std::unordered_map<int, int>> votes(numObjComps);

	for (size_t i = 0; i < obj.vertices.size(); ++i) {
		int oId = objCompIds[i];
		int tIndex = sbmd.barycentric[i].tetIndex;

		// get the Component ID of the currently bound tetrahedron
		if (tIndex >= 0 && tIndex < tetCompIds.size()) {
			int tId = tetCompIds[tIndex];
			votes[oId][tId]++;
		}
	}

	// identify the "winners" and correct the outliers
	for (int oId = 0; oId < numObjComps; ++oId) {
		if (votes[oId].empty()) continue;

		// find the Tet Component ID with the most votes
		int bestTetCompId = -1;
		int maxVotes = -1;
		for (auto& pair : votes[oId]) {
			if (pair.second > maxVotes) {
				maxVotes = pair.second;
				bestTetCompId = pair.first;
			}
		}

		// rebind the vertex that belongs to this ObjComp but is bound to the wrong TetComp
		// collect indices that need to be corrected and process them in parallel
		std::vector<int> verticesToFix;
		for (size_t i = 0; i < obj.vertices.size(); ++i) {
			if (objCompIds[i] == oId) {
				int currentTetIdx = sbmd.barycentric[i].tetIndex;
				int currentTetComp = (currentTetIdx >= 0) ? tetCompIds[currentTetIdx] : -1;

				// if the currently bound tetrahedron does not belong to the "winner" component, then a forced correction should be made
				if (currentTetComp != bestTetCompId) {
					verticesToFix.emplace_back(i);
				}
			}
		}

		#pragma omp parallel for
		for (int k = 0; k < verticesToFix.size(); ++k) {
			int vertIdx = verticesToFix[k];
			vec3 pt = obj.vertices[vertIdx];

			// perform brute force search in BestTetCompId (Search ONLY in the correct component)

			real bestMinWeight = -1e9;
			int bestTetIndex = -1;
			vec4 bestW = vec4::Zero();

			// for each all tetrahedrons
			for (size_t t = 0; t < tet.tetrahedrons.size(); ++t) {
				// only check tetrahedra that belong to the correct connected component
				if (tetCompIds[t] != bestTetCompId) continue;

				const TetShapeData& tetData = precomputedTets[t];

				if (pt.x() < tetData.minB.x() - 0.1 || pt.x() > tetData.maxB.x() + 0.1 ||
					pt.y() < tetData.minB.y() - 0.1 || pt.y() > tetData.maxB.y() + 0.1 ||
					pt.z() < tetData.minB.z() - 0.1 || pt.z() > tetData.maxB.z() + 0.1) {
					continue;
				}

				vec3 r = pt - tetData.origin;
				vec3 uvw = tetData.invBasis * r;
				real u = uvw.x();
				real v = uvw.y();
				real w = uvw.z();
				real w0 = 1.0 - u - v - w;

				real currentMin = std::min({ u, v, w, w0 });

				// as long as a contained point (with all weights >= 0) is found, it is the optimal result and the process should be stopped directly
				if (currentMin >= -1e-5) {
					bestMinWeight = currentMin;
					bestTetIndex = t;
					bestW = vec4(w0, u, v, w);
					break;
				}

				// otherwise, record the closest one
				if (currentMin > bestMinWeight) {
					bestMinWeight = currentMin;
					bestTetIndex = t;
					bestW = vec4(w0, u, v, w);
				}
			}
			 
			// update binding data
			if (bestTetIndex != -1) {
				sbmd.barycentric[vertIdx].tetIndex = bestTetIndex;
				sbmd.barycentric[vertIdx].vertexIndices = tet.tetrahedrons[bestTetIndex];

				// normalize weight
				vec4 clamped = bestW.cwiseMax(0.0);
				real sum = clamped.sum();
				if (sum > 1e-6) clamped /= sum;
				else clamped = vec4(0.25, 0.25, 0.25, 0.25);

				sbmd.barycentric[vertIdx].weights = clamped;
			}
		}
	}

}






/*
// XPBD constraints
void Deformation::XPBDStretchConstraints() {
	// XPBD alpha_tilde = alpha / (dt * dt)
	const real dt2 = time_step * time_step;
	const real alpha_tilde = stretchCompliance / dt2;

	#pragma omp parallel for schedule(static)
	for (int i = 0; i < tet_mesh->edges.size(); i++) {
		int2 edge = tet_mesh->edges[i];
		if (operationManager.IsBeingOperated(edge.x())) continue;
		if (operationManager.IsBeingOperated(edge.y())) continue;

		vec3 p0 = tet_mesh->prePositions[edge.x()];
		vec3 p1 = tet_mesh->prePositions[edge.y()];

		vec3 n = p0 - p1;
		real dist = n.norm();

		if (dist < 1e-7f) continue;
		n /= dist;

		// 1. C(x) = |x0 - x1| - d
		real C = dist - tet_mesh->distances[i];

		// 2. w0 + w1 + alpha_tilde
		// |grad|^2 = 1
		const real w0 = tet_mesh->invMass;
		const real w1 = tet_mesh->invMass;
		const real denominator = w0 + w1 + alpha_tilde;

		if (denominator < 1e-7f) continue;

		// 3. Lagrange Multiplier Delta
		// delta_lambda = (-C - alpha_tilde * lambda) / denominator
		real lambda_prev = tet_mesh->edgeLambdas[i];
		real delta_lambda = (-C - alpha_tilde * lambda_prev) / denominator;

		// 4. update Lambda
		tet_mesh->edgeLambdas[i] += delta_lambda;

		// 5. dx = w * n * delta_lambda
		// grad_p0 = n, grad_p1 = -n
		vec3 dp0 = w0 * n * delta_lambda;
		vec3 dp1 = -w1 * n * delta_lambda;

		#pragma omp atomic update
		tet_mesh->prePositions[edge.x()].x() += dp0.x();
		#pragma omp atomic update
		tet_mesh->prePositions[edge.x()].y() += dp0.y();
		#pragma omp atomic update
		tet_mesh->prePositions[edge.x()].z() += dp0.z();

		#pragma omp atomic update
		tet_mesh->prePositions[edge.y()].x() += dp1.x();
		#pragma omp atomic update
		tet_mesh->prePositions[edge.y()].y() += dp1.y();
		#pragma omp atomic update
		tet_mesh->prePositions[edge.y()].z() += dp1.z();
	}
}


void Deformation::XPBDVolumeConstraints() {
	const real dt2 = time_step * time_step;
	const real alpha_tilde = volumeCompliance / dt2;

	#pragma omp parallel for schedule(static)
	for (int i = 0; i < tet_mesh->tetrahedrons.size(); i++)  {
		int4 tet = tet_mesh->tetrahedrons[i];
		if (operationManager.IsBeingOperated(tet.x()) ||
			operationManager.IsBeingOperated(tet.y()) ||
			operationManager.IsBeingOperated(tet.z()) ||
			operationManager.IsBeingOperated(tet.w())) continue;

		vec3 p0 = tet_mesh->prePositions[tet.x()];
		vec3 p1 = tet_mesh->prePositions[tet.y()];
		vec3 p2 = tet_mesh->prePositions[tet.z()];
		vec3 p3 = tet_mesh->prePositions[tet.w()];

		vec3 grad0 = (p3 - p1).cross(p2 - p1);
		vec3 grad1 = (p2 - p0).cross(p3 - p0);
		vec3 grad2 = (p3 - p0).cross(p1 - p0);
		vec3 grad3 = (p1 - p0).cross(p2 - p0);

		// 1. C(x) = 6 * (Vol_curr - Vol_rest)
		real current6Vol = (p1 - p0).dot((p2 - p0).cross(p3 - p0));
		real rest6Vol = tet_mesh->volumes[i] * 6.0f;

		real C = current6Vol - rest6Vol;

		// 2. Sum(w * |grad|^2) + alpha_tilde
		const real invMass = tet_mesh->invMass;
		real w_sum_grad_sq = invMass * (grad0.squaredNorm() + grad1.squaredNorm() + grad2.squaredNorm() + grad3.squaredNorm());

		real denominator = w_sum_grad_sq + alpha_tilde;
		if (denominator < 1e-9f) continue;

		// 3. Delta Lambda
		real lambda_prev = tet_mesh->volLambdas[i];
		real delta_lambda = (-C - alpha_tilde * lambda_prev) / denominator;

		// 4. Lambda
		tet_mesh->volLambdas[i] += delta_lambda;

		// 5. dx = w * grad * delta_lambda
		vec3 dp0 = invMass * grad0 * delta_lambda;
		vec3 dp1 = invMass * grad1 * delta_lambda;
		vec3 dp2 = invMass * grad2 * delta_lambda;
		vec3 dp3 = invMass * grad3 * delta_lambda;

		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].x() += dp0.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].y() += dp0.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].z() += dp0.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].x() += dp1.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].y() += dp1.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].z() += dp1.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].x() += dp2.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].y() += dp2.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].z() += dp2.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].x() += dp3.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].y() += dp3.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].z() += dp3.z();
	}
}

void Deformation::XPBDEnergyConstraints() {
	const real dt2 = time_step * time_step;
	const real alpha_tilde = energyCompliance / dt2;

	#pragma omp parallel for schedule(static)
	for (int i = 0; i < tet_mesh->tetrahedrons.size(); i++) {
		int4 tet = tet_mesh->tetrahedrons[i];

		if (operationManager.IsBeingOperated(tet.x()) ||
			operationManager.IsBeingOperated(tet.y()) ||
			operationManager.IsBeingOperated(tet.z()) ||
			operationManager.IsBeingOperated(tet.w())) continue;

		vec3 p0 = tet_mesh->prePositions[tet.x()];
		vec3 p1 = tet_mesh->prePositions[tet.y()];
		vec3 p2 = tet_mesh->prePositions[tet.z()];
		vec3 p3 = tet_mesh->prePositions[tet.w()];

		vec3 p_center = (p0 + p1 + p2 + p3) * 0.25f;

		vec4 initialDists = tet_mesh->centerDistances[i];
		real d0 = initialDists.x();
		real d1 = initialDists.y();
		real d2 = initialDists.z();
		real d3 = initialDists.w();

		vec3 v0 = p0 - p_center;
		vec3 v1 = p1 - p_center;
		vec3 v2 = p2 - p_center;
		vec3 v3 = p3 - p_center;

		real dist0 = v0.norm();
		real dist1 = v1.norm();
		real dist2 = v2.norm();
		real dist3 = v3.norm();

		if (dist0 < 1e-9 || dist1 < 1e-9 || dist2 < 1e-9 || dist3 < 1e-9) continue;

		// C(x) = 0.5 * sum((dist - d)^2)
		real diff0 = dist0 - d0;
		real diff1 = dist1 - d1;
		real diff2 = dist2 - d2;
		real diff3 = dist3 - d3;

		real C = 0.5f * (diff0 * diff0 + diff1 * diff1 + diff2 * diff2 + diff3 * diff3);

		if (C < 1e-9f) continue;

		// Sum(w * |grad|^2) + alpha_tilde
		// |grad_i|^2 = diff_i^2
		// Sum(w * diff^2) = w * Sum(diff^2) = w * 2 * C
		const real invMass = tet_mesh->invMass;
		real w_sum_grad_sq = invMass * 2.0f * C;

		real denominator = w_sum_grad_sq + alpha_tilde;

		// Lagrange Multiplier Delta
		real lambda_prev = tet_mesh->energyLambdas[i];
		real delta_lambda = (-C - alpha_tilde * lambda_prev) / denominator;

		// Lambda
		tet_mesh->energyLambdas[i] += delta_lambda;

		// delta_x_i = w * grad_i * delta_lambda
		// grad_i = diff_i * direction_i

		vec3 dir0 = v0 / dist0;
		vec3 dir1 = v1 / dist1;
		vec3 dir2 = v2 / dist2;
		vec3 dir3 = v3 / dist3;

		vec3 dx0 = invMass * (diff0 * dir0) * delta_lambda;
		vec3 dx1 = invMass * (diff1 * dir1) * delta_lambda;
		vec3 dx2 = invMass * (diff2 * dir2) * delta_lambda;
		vec3 dx3 = invMass * (diff3 * dir3) * delta_lambda;

		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].x() += dx0.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].y() += dx0.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.x()].z() += dx0.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].x() += dx1.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].y() += dx1.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.y()].z() += dx1.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].x() += dx2.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].y() += dx2.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.z()].z() += dx2.z();

		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].x() += dx3.x();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].y() += dx3.y();
		#pragma omp atomic update
		tet_mesh->prePositions[tet.w()].z() += dx3.z();
	}

}
*/




