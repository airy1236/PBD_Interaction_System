#include "pressing.h"

void Pressing::Initialize(
	mat4f& modelMatrix,
	const int& window_width,
	const int& window_height) {

	this->modelMatrix = modelMatrix;
	this->window_width = window_width;
	this->window_height = window_height;
}

void Pressing::HandelInput(const Input& input, TetMesh& tet, Camera& camera) {
	tet_mesh = &tet;
	camera_ = &camera;

	// start
	if ((input.IsMouseButtonPressed(0) || input.IsRightTriggerPressed()) && !isPressing) {
		double xpos = 0.0, ypos = 0.0, zpos;
		input.GetMousePosition(xpos, ypos, zpos);
		
		Ray ray = Ray::ScreenPointToRay(*camera_, xpos, ypos, window_width, window_height);

		selectedVertexIndex = FindClosestVertex(ray);

		if (selectedVertexIndex != -1) {
			isPressing = true;

			pressStartWorldPosition = GetWorldPosition(selectedVertexIndex);
			currentPressPosition = pressStartWorldPosition;

			vec3 rawCameraDir = camera_->GetDirection().cast<real>().normalized();

			vec3 cameraToVertex = (pressStartWorldPosition - camera_->GetPosition().cast<real>()).normalized();
			real dirDot = rawCameraDir.dot(cameraToVertex);
			cameraWorldDir = (dirDot >= 0.1) ? rawCameraDir : -rawCameraDir;

			mat4 modelMatInv = modelMatrix.inverse().cast<real>();
			vec4 dirWorld4(cameraWorldDir.x(), cameraWorldDir.y(), cameraWorldDir.z(), 0.0f);
			vec4 dirLocal4 = modelMatInv * dirWorld4;
			cameraLocalDir = dirLocal4.head<3>().normalized();

			k = tet_mesh->mass / (0.001 * 0.001);


			initialLocalPositions.reserve(tet_mesh->positions.size());
			initialLocalPositions.clear();
			for (auto&& pos : tet_mesh->positions) { // cannot parallel
				initialLocalPositions.push_back(std::move(pos));
			}
		
			FindInfluencedVertices(selectedVertexIndex);
		}
	}

	// continue
	if ((input.IsMouseButtonPressed(0) || input.IsRightTriggerPressed()) && isPressing) {
		double xpos = 0.0, ypos = 0.0, zpos;
		input.GetMousePosition(xpos, ypos, zpos);

		UpdatePressPosition(xpos, ypos);
		UpdateVertexPositions();

		tet = std::move(*tet_mesh);
	}

	// end
	if ((!input.IsMouseButtonPressed(0) && !input.IsRightTriggerPressed()) && isPressing) {
		EndPress();
	}

}

int Pressing::FindClosestVertex(Ray ray) {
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

vec3 Pressing::GetWorldPosition(int index) {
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

vec3 Pressing::GetVertexNormal(int index) {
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

void Pressing::FindInfluencedVertices(int centerVertexIndex) {
	influencedVertices.clear();
	influencedVerticesList.clear();

	vec3 centerPos = GetWorldPosition(centerVertexIndex);
	const real maxDistance = influenceRadius;

	#pragma omp parallel for
	for (int i = 0; i < tet_mesh->positions.size(); ++i) {
		vec3 vertexWorldPos = GetWorldPosition(i);
		
		real distance = (centerPos - vertexWorldPos).norm();

		if (distance <= maxDistance && distance >= 0.0) {
			
			real distanceSq = distance * distance;

			real baseWeight = std::exp(-(distanceSq) / (2 * gaussianSigma * gaussianSigma));


			real finalWeight = minWeight + (1.0 - minWeight) * baseWeight;

			finalWeight = std::clamp(finalWeight, minWeight, (real)1.0);

			#pragma omp critical(map_access)
			{
				influencedVertices.emplace_back(i, finalWeight);
				influencedVerticesList[i] = finalWeight;
			}
		}
	}
}

void Pressing::UpdatePressPosition(double& xpos, double& ypos) {
	if (selectedVertexIndex == -1) return;

	vec3 rawCameraDir = camera_->GetDirection().cast<real>().normalized();
	vec3 cameraToVertex = (pressStartWorldPosition - camera_->GetPosition().cast<real>()).normalized();
	real dirDot = rawCameraDir.dot(cameraToVertex);
	cameraWorldDir = (dirDot >= 0.1) ? rawCameraDir : -rawCameraDir;

	mat4 modelMatInv = modelMatrix.inverse().cast<real>();
	vec4 dirWorld4(cameraWorldDir.x(), cameraWorldDir.y(), cameraWorldDir.z(), 0.0f);
	vec4 dirLocal4 = modelMatInv * dirWorld4;
	cameraLocalDir = dirLocal4.head<3>().normalized();

	Plane dragPlane(cameraWorldDir, pressStartWorldPosition);

	Ray ray = Ray::ScreenPointToRay(*camera_, xpos, ypos, window_width, window_height);
	real enter;
	if (dragPlane.RayCast(ray, enter)) {
		currentPressPosition = ray.GetPoint(enter);

		vec3 deltaToStart = currentPressPosition - pressStartWorldPosition;
		real inwardDot = deltaToStart.dot(cameraWorldDir);
		if (inwardDot < 0.0) {
			currentPressPosition = pressStartWorldPosition;
		}
	}
}

void Pressing::UpdateVertexPositions() {
	vec3 worldDelta = currentPressPosition - pressStartWorldPosition;

	real inwardWorldDot = worldDelta.dot(cameraWorldDir);
	worldDelta = cameraWorldDir * std::max(inwardWorldDot, (real)0.0);

	mat4 modelMatInv = modelMatrix.inverse().cast<real>();
	vec4 worldDelta4(worldDelta.x(), worldDelta.y(), worldDelta.z(), 0.0f);
	vec4 localDelta4 = modelMatInv * worldDelta4;
	vec3 localDelta = localDelta4.head<3>().normalized() * worldDelta.norm();

	#pragma omp parallel for schedule(static)
	for (int i = 0; i < influencedVertices.size(); ++i) {
		int vertexIndex = influencedVertices[i].first;
		real weight = influencedVertices[i].second;

		if (!IsVertexFacingCamera(vertexIndex)) continue;

		vec3 vertexLocalDelta = localDelta * weight * f_n_magnitude * 100.0f;

		real inwardLocalDot = vertexLocalDelta.dot(cameraLocalDir);
		vertexLocalDelta = cameraLocalDir * std::max(inwardLocalDot, (real)0.0);

		vec3 newPos = initialLocalPositions[vertexIndex] + vertexLocalDelta;

		#pragma omp atomic write
		tet_mesh->prePositions[vertexIndex][0] = newPos.x();
		#pragma omp atomic write
		tet_mesh->prePositions[vertexIndex][1] = newPos.y();
		#pragma omp atomic write
		tet_mesh->prePositions[vertexIndex][2] = newPos.z();

		#pragma omp atomic write
		tet_mesh->positions[vertexIndex][0] = newPos.x();
		#pragma omp atomic write
		tet_mesh->positions[vertexIndex][1] = newPos.y();
		#pragma omp atomic write
		tet_mesh->positions[vertexIndex][2] = newPos.z();
	}

}

bool Pressing::IsVertexFacingCamera(int vertexIndex) {

	vec3 vertexWorldPos = GetWorldPosition(vertexIndex);
	vec3 vertexNormal = GetVertexNormal(vertexIndex).normalized();

	vec3 vectorToCamera = (camera_->GetPosition().cast<real>() - vertexWorldPos).normalized();

	return vertexNormal.dot(vectorToCamera) > 0.1;
}


void Pressing::EndPress() {
	if (!isPressing) return;

	isPressing = false;
	selectedVertexIndex = -1;
	influencedVertices.clear();
	influencedVerticesList.clear();
	initialLocalPositions.clear();
}
