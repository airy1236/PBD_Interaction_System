#include "grasping.h"

void Grasping::Initialize(
	mat4f& modelMatrix,
	const int& window_width,
	const int& window_height) {

	this->modelMatrix = modelMatrix;
	this->window_width = window_width;
	this->window_height = window_height;
}

void Grasping::HandelInput(const Input& input, TetMesh& tet, Camera& camera) {
	tet_mesh = &tet;
	this->camera_ = &camera;

	// start
	if ((input.IsMouseButtonPressed(0) || input.IsRightTriggerPressed()) && !isGrasping) {
		double xpos = 0.0, ypos = 0.0, zpos;
		input.GetMousePosition(xpos, ypos, zpos);

		Ray ray = Ray::ScreenPointToRay(*camera_, xpos, ypos, window_width, window_height);

		selectedVertexIndex = FindClosestVertex(ray);

		if (selectedVertexIndex != -1)
		{
			isGrasping = true;
			graspStartWorldPosition = GetWorldPosition(selectedVertexIndex);

			// graspStartPosition = vec3(x, y, 0.0);
			currentGraspPosition = graspStartWorldPosition;

			// save initial local positions of all vertices
			initialLocalPositions.reserve(tet_mesh->positions.size());
			initialLocalPositions.clear();
			for (auto&& pos : tet_mesh->positions) { // cannot parallel
				initialLocalPositions.push_back(std::move(pos));
			}
			
			// find influenced vertices
			FindInfluencedVertices(selectedVertexIndex);
		}

	}

	// continue
	if ((input.IsMouseButtonPressed(0) || input.IsRightTriggerPressed()) && isGrasping) {
		double xpos = 0.0, ypos = 0.0, zpos;
		input.GetMousePosition(xpos, ypos, zpos);

		UpdateGraspPosition(xpos, ypos);
		UpdateVertexPositions();
		
		tet = std::move(*tet_mesh);
	}

	// end
	if ((!input.IsMouseButtonPressed(0) && !input.IsRightTriggerPressed()) && isGrasping) {
		EndGrasp();
	}

}

int Grasping::FindClosestVertex(Ray ray) {
	int closestIndex = -1;
	real minDistance = REALMAX;

	const real nearPlane = 0.1f; 
	const real farPlane = 100.0f;

	vec3 rayNearPoint = ray.origin + ray.direction * nearPlane;
	vec3 rayFarPoint = ray.origin + ray.direction * farPlane;
	const real rayLengthSq = (rayFarPoint - rayNearPoint).squaredNorm();

	#pragma omp parallel
	{
		real localMinDistance = REALMAX;
		int localClosestIndex = -1;

		#pragma omp for
		for (int i = 0; i < tet_mesh->positions.size(); ++i) {
			vec3 vertexWorldPos = GetWorldPosition(i);

			vec3 pointToRayOrigin = vertexWorldPos - ray.origin;
			real projScalar = pointToRayOrigin.dot(ray.direction);

			if (projScalar < nearPlane || projScalar > farPlane) {
				continue;
			}

			vec3 closestPointOnRay = ray.origin + ray.direction * projScalar;

			real distanceSq = (vertexWorldPos - closestPointOnRay).squaredNorm();
			real distance = std::sqrt(distanceSq);

			vec3 vectorToCamera = (ray.origin - vertexWorldPos).normalized();
			vec3 vertexNormal = GetVertexNormal(i);

			bool isFrontFacing = vertexNormal.dot(vectorToCamera) > 0.05;

			// square compare
			const real selectionRadiusSq = selectionRadius * selectionRadius;
			if (distanceSq < selectionRadiusSq && distance < localMinDistance && isFrontFacing) {
				localMinDistance = distance;
				localClosestIndex = i;
			}
		}

		#pragma omp critical
		{
			if (localClosestIndex != -1 && localMinDistance < minDistance) {
				minDistance = localMinDistance;
				closestIndex = localClosestIndex;
			}
		}
	}

	return closestIndex;
}

vec3 Grasping::GetWorldPosition(int index) {
	vec3 localPos = tet_mesh->positions[index];
	vec4 localPos4 = vec4(localPos.x(), localPos.y(), localPos.z(), 1.0f);

	mat4 modelMat = modelMatrix.cast<real>();
	vec4 worldPos4 = modelMat * localPos4;

	if (std::abs(worldPos4.w()) > EPSILON) {
		worldPos4 /= worldPos4.w();
	}

	vec3 worldPos = vec3(worldPos4.x(), worldPos4.y(), worldPos4.z());
	worldPos = vec3(
		std::round(worldPos.x() * 10000.0f) / 10000.0f,
		std::round(worldPos.y() * 10000.0f) / 10000.0f,
		std::round(worldPos.z() * 10000.0f) / 10000.0f
	);

	return worldPos;
}

vec3 Grasping::GetVertexNormal(int index) {
	real normalSum_x = 0.0;
	real normalSum_y = 0.0;
	real normalSum_z = 0.0;
	int faceCount = 0;

	#pragma omp parallel for reduction(+:normalSum_x, normalSum_y, normalSum_z, faceCount)
	for (int i = 0; i < tet_mesh->triangle.size(); i++)
	{
		int3 face = tet_mesh->triangle[i];

		if (face.x() == index || face.y() == index || face.z() == index)
		{
			vec3 faceNormal = tet_mesh->Normals[i];
			normalSum_x += faceNormal.x();
			normalSum_y += faceNormal.y();
			normalSum_z += faceNormal.z();

			faceCount += 1;
		}
	}

	vec3 normalSum = vec3(normalSum_x, normalSum_y, normalSum_z);
	return (faceCount > 0) ? normalSum.normalized() : vec3(0.0, 1.0, 0.0);
}

void Grasping::FindInfluencedVertices(int centerVertexIndex) {
	influencedVertices.clear();
	influencedVerticesList.clear();

	vec3 centerPos = GetWorldPosition(centerVertexIndex);
    
	#pragma omp parallel for
	for (int i = 0; i < tet_mesh->positions.size(); ++i) {
		vec3 vertexWorldPos = GetWorldPosition(i);
		real distance = (centerPos - vertexWorldPos).norm();

		// only process vertices within the affected radius
		if (distance <= influenceRadius && distance >= 0.0) {
			// normalized distance: map [0, maxInfluenceDistance] to [0, 1]
			real normalizedDistance = distance / influenceRadius;

			// weight calculation (ensure distance 0 ¡ú weight 1, maximum distance ¡ú weight minWeight, no vertex weight is 0)
			// basic attenuation (non-linear)
			real baseWeight = std::pow(1.0 - normalizedDistance, influenceFallOff);
			// mapped to the [minWeight, 1] range (to ensure all vertex weights ¡Ù 0 and the weight distribution is more balanced)
			real finalWeight = minWeight + (1.0 - minWeight) * baseWeight;

			// ensure the weights are within a valid range 
			finalWeight = std::clamp(finalWeight, minWeight, (real)1.0);

			#pragma omp critical(map_access)
			{
				influencedVertices.emplace_back(i, finalWeight);
				influencedVerticesList[i] = finalWeight;
			}
		}
	}
}

void Grasping::UpdateGraspPosition(double xpos, double ypos) {
	if (selectedVertexIndex == -1) return;

	Plane dragPlane = Plane(camera_->GetDirection().cast<real>(), graspStartWorldPosition);
	Ray ray = Ray::ScreenPointToRay(*camera_, xpos, ypos, window_width, window_height);

	real enter;
	if (dragPlane.RayCast(ray, enter)) {
		currentGraspPosition = ray.GetPoint(enter);
	}
}

void Grasping::UpdateVertexPositions() {
	if (selectedVertexIndex == -1 || initialLocalPositions.empty()) return;

	// calculate world space delta
	vec3 worldDelta = currentGraspPosition - graspStartWorldPosition;

	// transform to local space delta
	vec3 localDelta = (modelMatrix.inverse().cast<real>() * vec4(worldDelta[0], worldDelta[1], worldDelta[2], 0.0)).head<3>();
	
	#pragma omp parallel for schedule(static)
	for (int i = 0; i < influencedVertices.size(); ++i) {
		int vertexIndex = influencedVertices[i].first;
		real weight = influencedVertices[i].second;

		// calculate the vertex delta based on weight
		vec3 vertexDelta = localDelta * weight;

		// apply displacement from initial position
		vec3 newPos = initialLocalPositions[vertexIndex] + vertexDelta;

		// update pre-positions
		#pragma omp atomic write
		tet_mesh->prePositions[vertexIndex][0] = newPos.x();
		#pragma omp atomic write
		tet_mesh->prePositions[vertexIndex][1] = newPos.y();
		#pragma omp atomic write
		tet_mesh->prePositions[vertexIndex][2] = newPos.z();
		// update current position to ensure consistency
		#pragma omp atomic write
		tet_mesh->positions[vertexIndex][0] = newPos.x();
		#pragma omp atomic write
		tet_mesh->positions[vertexIndex][1] = newPos.y();
		#pragma omp atomic write
		tet_mesh->positions[vertexIndex][2] = newPos.z();
	}

}

void Grasping::EndGrasp() {
	if (!isGrasping) return;

	isGrasping = false;
	selectedVertexIndex = -1;
	influencedVertices.clear();
	influencedVerticesList.clear();
	initialLocalPositions.clear();
}