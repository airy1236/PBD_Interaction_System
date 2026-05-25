#include "cutting.h"

#include "../../render/delaunay.h"
#include "../../render/mesh_render.h"
#include "../../render/render_queue.h"
#include "../collision.h"

void Cutting::Initialize(
	mat4f& modelMatrix,
	const int& window_width,
	const int& window_height,
	Collision* collisionSystem) {

	this->modelMatrix = modelMatrix;
	this->window_width = window_width;
	this->window_height = window_height;

	this->collision_system = collisionSystem;

	// sphere_point = new Sphere();
}

void Cutting::HandleInput(const Input& input, TetMesh& tet, ObjMesh& obj, Camera& camera, bool& isUpdateObjMeshAndTetMesh) {
	// LOG_START_TIMER();

	tet_mesh = &tet;
	obj_mesh = &obj;
	camera_ = &camera;

	// create
	if ((input.IsKeyPressed(GLFW_KEY_C) || input.IsLeftTriggerPressed()) && !isCuttingPlaneCreated) {
		cutting_plane.Initialize();

		isCuttingPlaneCreated = true;

		cutting_plane.SetVisible(true);
	}

	// render
	if (isCuttingPlaneCreated) {
		if (!input.IsUseVR()) {  // normal mode
			cutting_plane.Render(*camera_);
		}
		else {
			// VR mode: submit drawing commands to the queue, and the main loop will replay each eye's view/proj/fbo
			CuttingPlane* cp = &cutting_plane; // pointer safe: cutting_plane is a member of Cutting, and its lifecycle exists within the frame
			RenderQueue::Get().Push([cp](const RenderContext& ctx) {
				cp->Render((Eigen::Matrix4f&)ctx.view, (Eigen::Matrix4f&)ctx.proj);
				});
		}
		
	}

	// start
	if ((input.IsMouseButtonPressed(GLFW_MOUSE_BUTTON_LEFT) || input.IsRightTriggerPressed()) && !isCutting) {
		isCutting = true;
	}

	// continue
	if ((input.IsMouseButtonPressed(GLFW_MOUSE_BUTTON_LEFT) || input.IsRightTriggerPressed()) && isCutting) {
		if (!input.IsUseVR()) { // normal mode
			double mx, my, mz; input.GetMousePosition(mx, my, mz);
			mouse_ray = Ray::ScreenPointToRay(*camera_, mx, my, window_width, window_height);
			cutting_plane.Update(mouse_ray, *camera_);
		}
		else { // VR mode
			Eigen::Vector3f handPos, handDir;
			if (input.GetRightHandWorldPos(handPos) && input.GetRightHandWorldDir(handDir)) {
				Ray controllerRay;
				controllerRay.origin = handPos.cast<double>(); // adapt types
				controllerRay.direction = handDir.cast<double>();
				cutting_plane.Update(controllerRay, *camera_);
			}
		}
	}

	// end
	if ((!input.IsMouseButtonPressed(GLFW_MOUSE_BUTTON_LEFT) && !input.IsRightTriggerPressed()) && isCutting && isCuttingPlaneCreated) {
		/// TODO: cutting

		// get plane to subsequent calculation
		Plane plane = cutting_plane.GetPlane();

		// 4 vertices of plane
		vec3 q0, q1, q2, q3;
		plane.CalculatePlaneCorners(4.0f, q0, q1, q2, q3);

		// cut obj mesh
		// LOG_START_TIMER();
		ObjMeshCutting(plane, q0, q1, q2, q3);
		// LOG_END_TIMER();

		// cut tet mesh
		// LOG_START_TIMER();
		TetMeshCutting(plane, q0, q1, q2, q3);
		// LOG_END_TIMER();


		// reset collision system
		if (collision_system && tet_mesh) {
			collision_system->ResetCollisionTopology(tet_mesh, modelMatrix.cast<float>());
		}

		DestroyCuttingPlane();
		EndCut();

		/*
		// test (add one vertex)
		obj_mesh->vertices.emplace_back(vec3(0.0, 0.0, -2.0));
		vec4f pos0 = modelMatrix * vec4f(0.0, 0.0, -2.0, 1.0);
		vec4f pos1 = modelMatrix * vec4f(obj_mesh->vertices[0].x(), obj_mesh->vertices[0].y(), obj_mesh->vertices[0].z(), 1.0);
		vec4f pos2 = modelMatrix * vec4f(obj_mesh->vertices[1].x(), obj_mesh->vertices[1].y(), obj_mesh->vertices[1].z(), 1.0);
		vec4f pos3 = modelMatrix * vec4f(obj_mesh->vertices[2].x(), obj_mesh->vertices[2].y(), obj_mesh->vertices[2].z(), 1.0);
		edgePoints.emplace_back(pos0.head<3>(), 0.08, vec3f(0.0, 1.0, 1.0));
		edgePoints.emplace_back(pos1.head<3>(), 0.08, vec3f(0.0, 0.0, 1.0));
		edgePoints.emplace_back(pos2.head<3>(), 0.08, vec3f(0.0, 0.0, 1.0));
		edgePoints.emplace_back(pos3.head<3>(), 0.08, vec3f(0.0, 0.0, 1.0));

		int newIndex = obj_mesh->vertices.size() - 1;

		obj_mesh->triangles.emplace_back(0);
		obj_mesh->triangles.emplace_back(newIndex);
		obj_mesh->triangles.emplace_back(2);

		obj_mesh->triangles.emplace_back(0);
		obj_mesh->triangles.emplace_back(1);
		obj_mesh->triangles.emplace_back(newIndex);

		obj_mesh->triangles.emplace_back(1);
		obj_mesh->triangles.emplace_back(2);
		obj_mesh->triangles.emplace_back(newIndex);

		obj_mesh->subMeshes[0].indexCount += 9;
		obj_mesh->RecalculateNormals();
		*/

		obj = std::move(*obj_mesh);
		tet = std::move(*tet_mesh);

		isUpdateObjMeshAndTetMesh = true;

	}


	// for (int i = 0; i < obj_mesh->vertices.size(); ++i) {
	//	 vec4f pos = modelMatrix * vec4f(obj_mesh->vertices[i].x(), obj_mesh->vertices[i].y(), obj_mesh->vertices[i].z(), 1.0f);
	//	 edgePoints.emplace_back(pos.head<3>(), 0.08, vec3f(0.0, 0.0, 1.0));
	// }
	 
	// sphere_point->Draw(edgePoints, *camera_);
	// sphere_point->Draw(facePoints, *camera_);

	// LOG_END_TIMER();
}

void Cutting::DestroyCuttingPlane() {
	cutting_plane.Destroy();
	isCuttingPlaneCreated = false;
}

void Cutting::EndCut() {
	isCutting = false;

	triCutInfos.clear();
	cutGeneratedVertices.clear();
	triVertexMap.clear();

	tetCutInfos.clear();
	tetVertexMap.clear();

	faceIntersectionPoints.clear();
	edgeIntersectionPoints.clear();

	faceIntersectionCount = 0;
	edgeIntersectionCount = 0;
}

void Cutting::ObjMeshCutting(Plane& plane, vec3& q0, vec3& q1, vec3& q2, vec3& q3) {
	edgeIntersectionPoints.clear();
	faceIntersectionPoints.clear();
	triCutInfos.clear();
	cutGeneratedVertices.clear();

	mat4 modelMatrix_ = modelMatrix.cast<real>();

	for (int i = 0; i < obj_mesh->triangles.size(); i += 3) {
		TriCutInfo cutInfo;

		cutInfo.triIndex = i / 3;       // triangle index
		cutInfo.origVerts = {
			obj_mesh->triangles[i + 0], // vertex 0 index
			obj_mesh->triangles[i + 1], // vertex 1 index
			obj_mesh->triangles[i + 2]  // vertex 2 index
		};

		// local space
		vec3 t0 = obj_mesh->vertices[cutInfo.origVerts[0]];
		vec3 t1 = obj_mesh->vertices[cutInfo.origVerts[1]];
		vec3 t2 = obj_mesh->vertices[cutInfo.origVerts[2]];

		// transform to world space
		t0 = (modelMatrix_ * vec4(t0[0], t0[1], t0[2], 1.0)).head<3>();
		t1 = (modelMatrix_ * vec4(t1[0], t1[1], t1[2], 1.0)).head<3>();
		t2 = (modelMatrix_ * vec4(t2[0], t2[1], t2[2], 1.0)).head<3>();

		cutInfo.cutState = AnalyzeTriangleCutState(t0, t1, t2, plane, q0, q1, q2, q3, cutInfo);

		triCutInfos.emplace_back(cutInfo);
	}

	// subdivision all triangles
	for (auto& cutInfo : triCutInfos) {
		if (cutInfo.cutState == TriCutState::TWO_EDGE) {
			SubdivisionTwoEV(cutInfo, plane);
		}
		else if (cutInfo.cutState == TriCutState::ONE_FACE_ONE_EDGE) {
			SubdivisionOneEVOneFV(cutInfo, plane);
		}
	}

	// delete triangle indices
	obj_mesh->triangles.erase(
		std::remove_if(obj_mesh->triangles.begin(), obj_mesh->triangles.end(),
			[](int x) { return x == -1; }), // lambda
		obj_mesh->triangles.end());
	obj_mesh->subMeshes[0].indexCount = obj_mesh->triangles.size();


	// find cutting plane edge loops
	std::vector<CutLoop> cutLoops = FindCutLoops(plane);
	
	// fill cutting plane
	if (!cutLoops.empty()) {
		// perform triangulation and filling for each ring
		for (size_t i = 0; i < cutLoops.size(); ++i) {
			const auto& loop = cutLoops[i];

			std::vector<vec3> loopVertices;
			std::vector<int> loopVertexIndices;

			for (int idx : loop.vertexIndices) {
				loopVertices.emplace_back(obj_mesh->vertices[idx]);
				loopVertexIndices.emplace_back(idx);
			}

			
			// SaveVerticesToTXT(loopVertexIndices, loopVertices, std::to_string(i) + "loops.txt");

			// bool success = 
			Delaunay::Triangulate(
				*obj_mesh, 
				loopVertexIndices, 
				loop.planeNormal);
		}

		// after the filling is completed, recalculate the normals of the entire mesh
		if (obj_mesh->GetVertexCount() > 0 && obj_mesh->GetTriangleCount() > 0) {
			obj_mesh->RecalculateNormals();

			//// if the model has UVs and normals, recalculate tangents
			//if (!obj_mesh->uv.empty() && !obj_mesh->normals.empty()) {
			//	try {
			//		obj_mesh->RecalculateTangents();
			//	}
			//	catch (const std::runtime_error& e) {
			//		LOG_ERROR("[Cutting] RecalculateTangents failed: %s", e.what());
			//	}
			//}
		}

	}
	else {
		LOG_INFO("[Cutting] No cut loops found, nothing to fill");
	}


	//int k = 0;
	//vec3f color = vec3f::Zero();
	//for (auto& loop : cutLoops) {
	//	if (k == 0) color = vec3f(1.0, 1.0, 0.8784);
	//	if (k == 1) color = vec3f(1.0, 0.0, 0.0);
	//	if (k == 2) color = vec3f(0.0, 1.0, 0.0);
	//	if (k == 3) color = vec3f(0.0, 0.0, 1.0);
	//	if (k == 4) color = vec3f(1.0, 1.0, 0.0);
	//	if (k == 5) color = vec3f(1.0, 0.0, 1.0);

	//	for (int i = 0; i < loop.vertexIndices.size(); ++i) {
	//		int index = loop.vertexIndices[i];
	//		vec3f pos = (modelMatrix * vec4f(obj_mesh->vertices[index].x(), obj_mesh->vertices[index].y(), obj_mesh->vertices[index].z(), 1.0f)).head<3>();
	//		edgePoints.emplace_back(pos, 0.02, color);
	//	}
	//	k++;
	//}

}

Cutting::TriCutState Cutting::AnalyzeTriangleCutState(
	vec3& t0, vec3& t1, vec3& t2,
	Plane& plane,
	vec3& q0, vec3& q1, vec3& q2, vec3& q3,
	TriCutInfo& cutInfo) {

	faceIntersectionCount = 0;
	edgeIntersectionCount = 0;

	cutInfo.estate = 0;

	Plane trianglePlane = Plane(t0, t1, t2);
	CalculateTriangleFaceIntersections(t0, t1, t2, trianglePlane, q0, q1, q2, q3, cutInfo);

	CalculateTriangleEdgeIntersections(t0, t1, t2, plane, q0, q1, q2, q3, cutInfo);

	if (edgeIntersectionCount == 2 && faceIntersectionCount == 0) {
		return TriCutState::TWO_EDGE;
	}
	else if (edgeIntersectionCount == 1 && faceIntersectionCount == 1) {
		return TriCutState::ONE_FACE_ONE_EDGE;
	}

	return TriCutState::NONE;
}

void Cutting::CalculateTriangleFaceIntersections(
	vec3& t0, vec3& t1, vec3& t2,
	Plane& plane,
	vec3& q0, vec3& q1, vec3& q2, vec3& q3,
	TriCutInfo& cutInfo) {

	std::vector<std::pair<vec3, vec3>> quadEdges{ {q0, q1}, {q1, q2}, {q2, q3}, {q3, q0} };

	for (int i = 0; i < 4; ++i) {
		vec3 p = quadEdges[i].first;
		vec3 q = quadEdges[i].second;
		vec3 dir = (q - p).normalized();

		Ray ray = Ray(p, dir);
		real distance = 0.0;
		if (plane.RayCast(ray, distance)) {
			if (distance >= 0.0 && distance <= cutting_plane.GetPlaneSize()) {
				vec3 intersection = p + distance * dir;

				if (IsPointInTriangle(intersection, t0, t1, t2)) {
					faceIntersectionCount++;

					// add to mesh (1 fv)
					mat4 modelInv = modelMatrix.inverse().cast<real>();
					vec4 localPoint = modelInv * vec4(intersection[0], intersection[1], intersection[2], 1.0); // world to local
					vec3 localPos = localPoint.head<3>();

					
					obj_mesh->vertices.emplace_back(localPos);
					cutInfo.fvIndex = obj_mesh->vertices.size() - 1; // new vertex index
					
					cutInfo.fvIndex = AddTriangleVertexWithMerge(localPos, true);

					cutGeneratedVertices.insert(cutInfo.fvIndex);

					faceIntersectionPoints.emplace_back(intersection);

					// facePoints.emplace_back(intersection.cast<float>(), 0.05f, vec3f(1.0, 1.0, 0.8784));
				}
			}
		}

	}

}

void Cutting::CalculateTriangleEdgeIntersections(
	vec3& t0, vec3& t1, vec3& t2,
	Plane& plane,
	vec3& q0, vec3& q1, vec3& q2, vec3& q3,
	TriCutInfo& cutInfo) {

	real d0 = plane.GetDistanceToPoint(t0);
	real d1 = plane.GetDistanceToPoint(t1);
	real d2 = plane.GetDistanceToPoint(t2);

	d0 = (std::abs(d0) < EPSILON ? 0.0 : d0);
	d1 = (std::abs(d1) < EPSILON ? 0.0 : d1);
	d2 = (std::abs(d2) < EPSILON ? 0.0 : d2);

	// add edge intersection points to array
	if (d0 * d1 < 0) { // AB (t0-t1)
		AddTriangleEdgeIntersection(t0, t1, plane, q0, q1, q2, q3, cutInfo, 4);
	}
	if (d1 * d2 < 0) { // BC (t1-t2)
		AddTriangleEdgeIntersection(t1, t2, plane, q0, q1, q2, q3, cutInfo, 2);
	}
	if (d2 * d0 < 0) { // CA (t2-t0)
		AddTriangleEdgeIntersection(t2, t0, plane, q0, q1, q2, q3, cutInfo, 1);
	}

}

void Cutting::AddTriangleEdgeIntersection(
	vec3& start, vec3& end,
	Plane& plane,
	vec3& q0, vec3& q1, vec3& q2, vec3& q3,
	TriCutInfo& cutInfo, 
	int edgeCode) {

	vec3 dir = end - start;
	Ray edgeRay = Ray(start, dir.normalized());
	real distance = 0.0;
	if (plane.RayCast(edgeRay, distance)) {
		if (distance >= 0 && distance <= dir.norm()) {
			vec3 intersection = edgeRay.GetPoint(distance);

			// check whether the intersection point is within the quadrangle
			if (IsPointInQuad(intersection, q0, q1, q2, q3)) {

				// check if it is already in the edge intersection (remove duplicates)
				bool isDuplicate = false;
				for (int i = 0; i < faceIntersectionPoints.size(); ++i) {
					if ((intersection - faceIntersectionPoints[i]).norm() < EPSILON) {
						isDuplicate = true;
						break;
					}
				}

				if (!isDuplicate) {
					edgeIntersectionCount++;

					cutInfo.estate += edgeCode;

					// add to mesh (2 ev)
					mat4 modelInv = modelMatrix.inverse().cast<real>();

					const vec3 planeNormal = plane.normal;

					// first
					vec3 posSideWorld = intersection + planeNormal * cut_offset;
					vec4 posSideLocal = modelInv * vec4(posSideWorld[0], posSideWorld[1], posSideWorld[2], 1.0);
					obj_mesh->vertices.emplace_back(posSideLocal.head<3>());
					//int posSideIdx = obj_mesh->vertices.size() - 1;

					// second
					vec3 negSideWorld = intersection - planeNormal * cut_offset;
					vec4 negSideLocal = modelInv * vec4(negSideWorld[0], negSideWorld[1], negSideWorld[2], 1.0);
					obj_mesh->vertices.emplace_back(negSideLocal.head<3>());
					//int negSideIdx = obj_mesh->vertices.size() - 1;

					int posSideIdx = AddTriangleVertexWithMerge(posSideLocal.head<3>(), true);
					int negSideIdx = AddTriangleVertexWithMerge(negSideLocal.head<3>(), true);


					cutGeneratedVertices.insert(posSideIdx);
					cutGeneratedVertices.insert(negSideIdx);


					cutInfo.evSideIndices[edgeCode] = { posSideIdx, negSideIdx };


					edgeIntersectionPoints.emplace_back(intersection);

					// edgePoints.emplace_back(intersection.cast<float>(), 0.005f, vec3f(1.0f, 0.0f, 0.0f));
				}
			}
		}
	}

}

bool Cutting::IsPointInQuad(const vec3& point, const vec3& q0, const vec3& q1, const vec3& q2, const vec3& q3) {
	return IsPointInTriangle(point, q0, q1, q2) || IsPointInTriangle(point, q0, q2, q3);
}

bool Cutting::IsPointInTriangle(const vec3& point, const vec3& t0, const vec3& t1, const vec3& t2) {
	vec3 v0 = t1 - t0;
	vec3 v1 = t2 - t0;
	vec3 v2 = point - t0;

	real dot00 = v0.dot(v0);
	real dot01 = v0.dot(v1);
	real dot02 = v0.dot(v2);
	real dot11 = v1.dot(v1);
	real dot12 = v1.dot(v2);

	real denominator = dot00 * dot11 - dot01 * dot01;

	if (std::abs(denominator) < EPSILON) return false;

	real invDenom = 1.0 / denominator;
	real u = (dot11 * dot02 - dot01 * dot12) * invDenom;
	real v = (dot00 * dot12 - dot01 * dot02) * invDenom;

	return (u >= -EPSILON) && (v >= -EPSILON) && (u + v <= 1 + EPSILON);
}

void Cutting::SubdivisionTwoEV(TriCutInfo& cutInfo, Plane& plane) {
	int v0 = cutInfo.origVerts[0];
	int v1 = cutInfo.origVerts[1];
	int v2 = cutInfo.origVerts[2];

	int ev0Pos = -1, ev1Pos = -1; // positive edge intersection index
	int ev0Neg = -1, ev1Neg = -1; // negative edge intersection index

	// delete original triangle indices flags
	int origTriStart = cutInfo.triIndex * 3;
	obj_mesh->triangles[origTriStart + 0] = -1;
	obj_mesh->triangles[origTriStart + 1] = -1;
	obj_mesh->triangles[origTriStart + 2] = -1;

	// subdivision
	if (cutInfo.estate == 6) { // v0-v1 + v1-v2
		ev0Pos = cutInfo.evSideIndices[4].first;
		ev0Neg = cutInfo.evSideIndices[4].second;
		ev1Pos = cutInfo.evSideIndices[2].first;
		ev1Neg = cutInfo.evSideIndices[2].second;

		vec3 localV1 = obj_mesh->vertices[v1];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		bool isV1Positive = v1Distance > EPSILON;

		// add triangles
		if (isV1Positive) {
			obj_mesh->triangles.emplace_back(ev0Pos);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(ev1Pos);

			obj_mesh->triangles.emplace_back(ev0Neg);
			obj_mesh->triangles.emplace_back(ev1Neg);
			obj_mesh->triangles.emplace_back(v0);

			obj_mesh->triangles.emplace_back(ev1Neg);
			obj_mesh->triangles.emplace_back(v2);
			obj_mesh->triangles.emplace_back(v0);
		}
		else {
			obj_mesh->triangles.emplace_back(ev0Neg);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(ev1Neg);

			obj_mesh->triangles.emplace_back(ev0Pos);
			obj_mesh->triangles.emplace_back(ev1Pos);
			obj_mesh->triangles.emplace_back(v0);

			obj_mesh->triangles.emplace_back(ev1Pos);
			obj_mesh->triangles.emplace_back(v2);
			obj_mesh->triangles.emplace_back(v0);
		}
		// vec4f p0 = modelMatrix * vec4f(obj_mesh->vertices[ev0Neg].x(), obj_mesh->vertices[ev0Neg].y(), obj_mesh->vertices[ev0Neg].z(), 1.0f);
		// vec4f p1 = modelMatrix * vec4f(obj_mesh->vertices[ev1Neg].x(), obj_mesh->vertices[ev1Neg].y(), obj_mesh->vertices[ev1Neg].z(), 1.0f);
		// vec4f p2 = modelMatrix * vec4f(obj_mesh->vertices[v2].x(), obj_mesh->vertices[v2].y(), obj_mesh->vertices[v2].z(), 1.0f);
		// edgePoints.emplace_back(p0.head<3>() + vec3f(0.01, 0.01, 0.01), 0.05, vec3f(0.0, 1.0, 0.0));
		// edgePoints.emplace_back(p1.head<3>(), 0.05, vec3f(1.0, 0.0, 0.0));
		// edgePoints.emplace_back(p2.head<3>(), 0.05, vec3f(0.0, 0.0, 1.0));

	}
	else if (cutInfo.estate == 5) { // v0-v1 + v2-v0
		ev0Pos = cutInfo.evSideIndices[4].first;
		ev0Neg = cutInfo.evSideIndices[4].second;
		ev1Pos = cutInfo.evSideIndices[1].first;
		ev1Neg = cutInfo.evSideIndices[1].second;

		vec3 localV0 = obj_mesh->vertices[v0];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		bool isV0Positive = v0Distance > EPSILON;

		// add triangles
		if (isV0Positive) {
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(ev1Neg);
			obj_mesh->triangles.emplace_back(ev0Neg);

			obj_mesh->triangles.emplace_back(ev1Pos);
			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(ev0Pos);

			obj_mesh->triangles.emplace_back(v2);
			obj_mesh->triangles.emplace_back(ev1Neg);
			obj_mesh->triangles.emplace_back(v1);
		}
		else {
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(ev1Pos);
			obj_mesh->triangles.emplace_back(ev0Pos);

			obj_mesh->triangles.emplace_back(ev1Neg);
			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(ev0Neg);

			obj_mesh->triangles.emplace_back(v2);
			obj_mesh->triangles.emplace_back(ev1Pos);
			obj_mesh->triangles.emplace_back(v1);
		}

		//vec4f p0 = modelMatrix * vec4f(obj_mesh->vertices[ev0Neg].x(), obj_mesh->vertices[ev0Neg].y(), obj_mesh->vertices[ev0Neg].z(), 1.0f);
		//vec4f p1 = modelMatrix * vec4f(obj_mesh->vertices[ev1Neg].x(), obj_mesh->vertices[ev1Neg].y(), obj_mesh->vertices[ev1Neg].z(), 1.0f);
		//vec4f p2 = modelMatrix * vec4f(obj_mesh->vertices[v1].x(), obj_mesh->vertices[v1].y(), obj_mesh->vertices[v1].z(), 1.0f);
		//edgePoints.emplace_back(p0.head<3>() + vec3f(0.01, 0.01, 0.01), 0.05, vec3f(0.0, 1.0, 0.0));
		//edgePoints.emplace_back(p1.head<3>(), 0.05, vec3f(1.0, 0.0, 0.0));
		//edgePoints.emplace_back(p2.head<3>(), 0.05, vec3f(0.0, 0.0, 1.0));
	}
	else if (cutInfo.estate == 3) { // v1-v2 + v2-v0
		ev0Pos = cutInfo.evSideIndices[2].first;
		ev0Neg = cutInfo.evSideIndices[2].second;
		ev1Pos = cutInfo.evSideIndices[1].first;
		ev1Neg = cutInfo.evSideIndices[1].second;

		vec3 localV2 = obj_mesh->vertices[v2];
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV2Positive = v2Distance > EPSILON;

		// add triangles
		if (isV2Positive) {
			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(ev1Neg);

			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(ev0Neg);
			obj_mesh->triangles.emplace_back(ev1Neg);

			obj_mesh->triangles.emplace_back(ev0Pos);
			obj_mesh->triangles.emplace_back(v2);
			obj_mesh->triangles.emplace_back(ev1Pos);

		}
		else {
			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(ev1Pos);

			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(ev0Pos);
			obj_mesh->triangles.emplace_back(ev1Pos);

			obj_mesh->triangles.emplace_back(ev0Neg);
			obj_mesh->triangles.emplace_back(v2);
			obj_mesh->triangles.emplace_back(ev1Neg);

			// vec4f p0 = modelMatrix * vec4f(obj_mesh->vertices[ev0Neg].x(), obj_mesh->vertices[ev0Neg].y(), obj_mesh->vertices[ev0Neg].z(), 1.0f);
			// vec4f p1 = modelMatrix * vec4f(obj_mesh->vertices[ev1Neg].x(), obj_mesh->vertices[ev1Neg].y(), obj_mesh->vertices[ev1Neg].z(), 1.0f);
			// vec4f p2 = modelMatrix * vec4f(obj_mesh->vertices[v2].x(), obj_mesh->vertices[v2].y(), obj_mesh->vertices[v2].z(), 1.0f);
			// edgePoints.emplace_back(p0.head<3>() + vec3f(0.01, 0.01, 0.01), 0.05, vec3f(0.0, 1.0, 0.0));
			// edgePoints.emplace_back(p1.head<3>(), 0.05, vec3f(1.0, 0.0, 0.0));
			// edgePoints.emplace_back(p2.head<3>(), 0.05, vec3f(0.0, 0.0, 1.0));
		}
	}

}

void Cutting::SubdivisionOneEVOneFV(TriCutInfo& cutInfo, Plane& plane) {
	int v0 = cutInfo.origVerts[0];
	int v1 = cutInfo.origVerts[1];
	int v2 = cutInfo.origVerts[2];
	//int ev = cutInfo.evIndices[0];
	int fv = cutInfo.fvIndex;

	int evPosIdx = -1; // positive edge intersection index
	int evNegIdx = -1; // negative edge intersection index
	if (cutInfo.evSideIndices.count(cutInfo.estate)) {
		evPosIdx = cutInfo.evSideIndices[cutInfo.estate].first;
		evNegIdx = cutInfo.evSideIndices[cutInfo.estate].second;
	}

	// delete original triangle indices flags
	int origTriStart = cutInfo.triIndex * 3;
	obj_mesh->triangles[origTriStart + 0] = -1;
	obj_mesh->triangles[origTriStart + 1] = -1;
	obj_mesh->triangles[origTriStart + 2] = -1;

	if (cutInfo.estate == 4) { // v0-v1
		vec3 localV1 = obj_mesh->vertices[v1];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		bool isV1Positive = v1Distance > EPSILON;

		if (isV1Positive) {
			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(evNegIdx);
			obj_mesh->triangles.emplace_back(fv);

			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v2);

			obj_mesh->triangles.emplace_back(evPosIdx);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(fv);

			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(v2);
		}
		else {
			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(evPosIdx);
			obj_mesh->triangles.emplace_back(fv);

			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v2);

			obj_mesh->triangles.emplace_back(evNegIdx);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(fv);

			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(v2);
		}
	}
	else if (cutInfo.estate == 2) { // v1-v2
		vec3 localV0 = obj_mesh->vertices[v0];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		bool isV0Positive = v0Distance > EPSILON;

		if (isV0Positive) {
			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(fv);

			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v2);

			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(evPosIdx);

			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(evNegIdx);
			obj_mesh->triangles.emplace_back(v2);
		}
		else {
			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(fv);

			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v2);

			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(evNegIdx);

			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(evPosIdx);
			obj_mesh->triangles.emplace_back(v2);
		}
	}
	else if (cutInfo.estate == 1) { // v2-v0
		vec3 localV2 = obj_mesh->vertices[v2];
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV2Positive = v2Distance > EPSILON;

		if (isV2Positive) {
			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(fv);

			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(evNegIdx);

			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v2);
			obj_mesh->triangles.emplace_back(evPosIdx);

			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(v2);
		}
		else {
			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(fv);

			obj_mesh->triangles.emplace_back(v0);
			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(evPosIdx);

			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v2);
			obj_mesh->triangles.emplace_back(evNegIdx);

			obj_mesh->triangles.emplace_back(fv);
			obj_mesh->triangles.emplace_back(v1);
			obj_mesh->triangles.emplace_back(v2);
		}
	}

}

std::map<std::pair<int, int>, int> Cutting::BuildEdgeTable() {
	std::map<std::pair<int, int>, int> edgeTable;
	#pragma omp parallel
	{
		std::map<std::pair<int, int>, int> localEdgeTable;

		#pragma omp for
		for (int i = 0; i < static_cast<int>(obj_mesh->triangles.size()); i += 3) {
			int v0 = obj_mesh->triangles[i + 0];
			int v1 = obj_mesh->triangles[i + 1];
			int v2 = obj_mesh->triangles[i + 2];

			if (v0 == -1 || v1 == -1 || v2 == -1) continue;

			if (cutGeneratedVertices.count(v0) && cutGeneratedVertices.count(v1)) {
				std::pair<int, int> orderedEdge = (v0 < v1) ? std::make_pair(v0, v1) : std::make_pair(v1, v0);
				localEdgeTable[orderedEdge]++;
			}
			if (cutGeneratedVertices.count(v1) && cutGeneratedVertices.count(v2)) {
				std::pair<int, int> orderedEdge = (v1 < v2) ? std::make_pair(v1, v2) : std::make_pair(v2, v1);
				localEdgeTable[orderedEdge]++;
			}
			if (cutGeneratedVertices.count(v2) && cutGeneratedVertices.count(v0)) {
				std::pair<int, int> orderedEdge = (v2 < v0) ? std::make_pair(v2, v0) : std::make_pair(v0, v2);
				localEdgeTable[orderedEdge]++;
			}
		}

		#pragma omp critical
		{
			for (const auto& entry : localEdgeTable) {
				edgeTable[entry.first] += entry.second;
			}
		}
	}

	//for (auto& it : edgeTable) {
	//	int idx0 = it.first.first;
	//	int idx1 = it.first.second;
	//	vec3f pos0 = (modelMatrix * vec4f(obj_mesh->vertices[idx0].x(), obj_mesh->vertices[idx0].y(), obj_mesh->vertices[idx0].z(), 1.0f)).head<3>();
	//	vec3f pos1 = (modelMatrix * vec4f(obj_mesh->vertices[idx1].x(), obj_mesh->vertices[idx1].y(), obj_mesh->vertices[idx1].z(), 1.0f)).head<3>();

	//	edgePoints.emplace_back(pos0 + vec3f(0.01, 0.01, 0.01), 0.008, vec3f(1.0, 0.0, 0.0));
	//	edgePoints.emplace_back(pos1, 0.008, vec3f(0.0, 1.0, 0.0));

	//	std::cout << idx0 << " " << idx1 << " " << it.second << std::endl;
	//}

	return edgeTable;
}


// calculate the normal of a polygon (Newell's Method)
vec3 CalculateLoopNormal(const std::vector<int>& indices, const std::vector<vec3>& allVertices) {
	vec3 normal = vec3::Zero();
	for (size_t i = 0; i < indices.size(); ++i) {
		const vec3& curr = allVertices[indices[i]];
		const vec3& next = allVertices[indices[(i + 1) % indices.size()]];
		normal.x() += (curr.y() - next.y()) * (curr.z() + next.z());
		normal.y() += (curr.z() - next.z()) * (curr.x() + next.x());
		normal.z() += (curr.x() - next.x()) * (curr.y() + next.y());
	}
	return normal.normalized();
}

void Cutting::EnsureLoopDirection(CutLoop& loop) {
	if (loop.vertexIndices.size() < 3) return;

	vec3 loopNormal = CalculateLoopNormal(loop.vertexIndices, obj_mesh->vertices);

	if (loopNormal.dot(loop.planeNormal) < 0) {
		std::reverse(loop.vertexIndices.begin(), loop.vertexIndices.end());
	}
}

bool Cutting::IsFaceVertex(int idx) {
	if (cutGeneratedVertices.count(idx)) {
		bool isFV = true;
		for (const auto& cutInfo : triCutInfos) {
			for (const auto& pair : cutInfo.evSideIndices) {
				if (pair.second.first == idx || pair.second.second == idx) {
					isFV = false;
					break;
				}
			}
			if (!isFV) break;
		}
		return isFV;
	}
	return false;
}

void Cutting::BuildLoopsFromBoundaryEdges(
	const std::vector<std::pair<int, int>>& boundaryEdges,
	Plane& plane,
	std::vector<CutLoop>& cutLoops) {

	std::unordered_map<int, std::list<int>> adjacency;
	for (const auto& edge : boundaryEdges) {
		adjacency[edge.first].emplace_back(edge.second);
		adjacency[edge.second].emplace_back(edge.first);
	}

	// topological tracing
	while (!adjacency.empty()) {
		std::vector<int> rawLoopIndices;

		int startVertex = adjacency.begin()->first;
		int currentVertex = startVertex;

		// trace a single circuit
		while (true) {
			rawLoopIndices.emplace_back(currentVertex);

			auto it = adjacency.find(currentVertex);
			if (it == adjacency.end() || it->second.empty()) {
				if (it != adjacency.end()) adjacency.erase(it);
				break;
			}

			int nextVertex = it->second.front();
			it->second.pop_front();
			if (it->second.empty()) {
				adjacency.erase(it);
			}

			auto nextIt = adjacency.find(nextVertex);
			if (nextIt != adjacency.end()) {
				auto neighborIt = std::find(nextIt->second.begin(), nextIt->second.end(), currentVertex);
				if (neighborIt != nextIt->second.end()) {
					nextIt->second.erase(neighborIt);
				}
			}

			if (nextVertex == startVertex) {
				break;
			}
			currentVertex = nextVertex;
		}

		if (rawLoopIndices.size() < 3) continue;

		// detect FV and decide whether to split
		std::vector<int> fvPositions; 
		for (int i = 0; i < rawLoopIndices.size(); ++i) {
			if (IsFaceVertex(rawLoopIndices[i])) {
				fvPositions.emplace_back(i);
			}
		}

		// temporary storage of pending loop list
		std::vector<CutLoop> processedLoops;

		if (fvPositions.size() == 2) {
			// this is a Loop generated by partial cutting, which requires splitting
			// LOG_INFO("[Cutting] Found loop with 2 FVs, splitting into two loops");

			int pos1 = fvPositions[0];
			int pos2 = fvPositions[1];

			CutLoop loop1, loop2;

			// Loop 1: from pos1 to pos2
			for (int i = pos1; i <= pos2; ++i) {
				loop1.vertexIndices.emplace_back(rawLoopIndices[i]);
			}

			// Loop 2: from pos2 to end + from start pos1
			for (int i = pos2; i < rawLoopIndices.size(); ++i) {
				loop2.vertexIndices.emplace_back(rawLoopIndices[i]);
			}
			for (int i = 0; i <= pos1; ++i) {
				loop2.vertexIndices.emplace_back(rawLoopIndices[i]);
			}

			// only add it if the split Loop is valid
			if (loop1.vertexIndices.size() >= 3) processedLoops.emplace_back(loop1);
			if (loop2.vertexIndices.size() >= 3) processedLoops.emplace_back(loop2);

		}
		else {
			// ordinary closed Loop (with 0 or 1 FV), or other extremely complex situations
			CutLoop loop;
			loop.vertexIndices = rawLoopIndices;
			processedLoops.emplace_back(loop);
		}

		//  post-processing: calculate normal vectors and correct their directions
		for (auto& loop : processedLoops) {
			// calculate geometric center
			vec3 center = vec3::Zero();
			for (int idx : loop.vertexIndices) {
				center += obj_mesh->vertices[idx];
			}
			center /= (real)loop.vertexIndices.size();

			vec3 worldCenter = (modelMatrix.cast<real>() *
				vec4(center.x(), center.y(), center.z(), 1.0)).head<3>();

			// std::cout << worldCenter << std::endl;
			// edgePoints.emplace_back(worldCenter.cast<float>(), 0.01, worldCenter.cast<float>());
			// edgePoints.emplace_back(plane.normal.cast<float>(), 0.008, vec3f::Identity());


			// calculate the distance from a plane
			real signedDistance = plane.GetDistanceToPoint(worldCenter);
			// std::cout << signedDistance << std::endl;
			// set normal 
			if (signedDistance >= 0) {
				loop.planeNormal = plane.normal;
			}
			else {
				loop.planeNormal = -plane.normal;
			}

			// forced execution direction correction (Reverse Winding Order if needed)
			EnsureLoopDirection(loop);

			// add to result
			cutLoops.emplace_back(loop);
		}
	}
}

std::vector<Cutting::CutLoop> Cutting::FindCutLoops(Plane& plane) {
	std::vector<CutLoop> cutLoops;

	// build edge table
	std::map<std::pair<int, int>, int> edgeTable = BuildEdgeTable();
	std::vector<std::pair<int, int>> boundaryEdges;
	boundaryEdges.reserve(edgeTable.size());

	#pragma omp parallel for
	for (int i = 0; i < static_cast<int>(edgeTable.size()); ++i) {
		auto it = std::next(edgeTable.begin(), i);

		if (it->second == 1) {
			#pragma omp critical
			{
				boundaryEdges.emplace_back(it->first);
			}
		}
	}

	// construct and handle loops
	BuildLoopsFromBoundaryEdges(boundaryEdges, plane, cutLoops);

	return cutLoops;
}


void Cutting::TetMeshCutting(Plane& plane, vec3& q0, vec3& q1, vec3& q2, vec3& q3) {
	faceIntersectionPoints.clear();
	edgeIntersectionPoints.clear();
	tetCutInfos.clear();

	mat4 modelMatrix_ = modelMatrix.cast<real>();

	for (int i = 0; i < tet_mesh->tetrahedrons.size(); ++i) {
		TetCutInfo cutInfo;

		int idx0 = tet_mesh->tetrahedrons[i][0];
		int idx1 = tet_mesh->tetrahedrons[i][1];
		int idx2 = tet_mesh->tetrahedrons[i][2];
		int idx3 = tet_mesh->tetrahedrons[i][3];
		
		cutInfo.tetIndex = i;
		cutInfo.origVerts = { idx0, idx1, idx2, idx3 };

		vec3 t0 = tet_mesh->positions[idx0];
		vec3 t1 = tet_mesh->positions[idx1];
		vec3 t2 = tet_mesh->positions[idx2];
		vec3 t3 = tet_mesh->positions[idx3];

		t0 = (modelMatrix_ * vec4(t0[0], t0[1], t0[2], 1.0)).head<3>();
		t1 = (modelMatrix_ * vec4(t1[0], t1[1], t1[2], 1.0)).head<3>();
		t2 = (modelMatrix_ * vec4(t2[0], t2[1], t2[2], 1.0)).head<3>();
		t3 = (modelMatrix_ * vec4(t3[0], t3[1], t3[2], 1.0)).head<3>();

		cutInfo.cutState = AnalyzeTetrahedronCutState(t0, t1, t2, t3, plane, q0, q1, q2, q3, cutInfo);
		
		// std::cout << cutInfo.estate << " " << cutInfo.fstate << std::endl;
		// std::cout << edgeIntersectionCount << " " << faceIntersectionCount << std::endl;

		tetCutInfos.emplace_back(cutInfo);
	}
	
	// subdivision
	for (auto& cutInfo : tetCutInfos) {
		if (cutInfo.cutState == TetCutState::THREE_EDGE) {
			SubdivisionThreeEV(cutInfo, plane);
		}
		else if (cutInfo.cutState == TetCutState::FOUR_EDGE) {
			SubdivisionFourEV(cutInfo, plane);
		}
		else if (cutInfo.cutState == TetCutState::ONE_EDGE_TWO_FACE) {
			SubdivisionOneEVTwoFV(cutInfo, plane);
		}
		else if (cutInfo.cutState == TetCutState::TWO_EDGE_TWO_FACE) {
			SubdivisionTwoEVTwoFV(cutInfo, plane);
		}
		else if (cutInfo.cutState == TetCutState::THREE_EDGE_TWO_FACE) {
			SubdivisionThreeEVTwoFV(cutInfo, plane);
		}

	}

	// delete original tetrahedron indices
	tet_mesh->tetrahedrons.erase(
		std::remove_if(tet_mesh->tetrahedrons.begin(), tet_mesh->tetrahedrons.end(),
			[](int4 tet) { return tet == int4(-1, -1, -1, -1); }),
		tet_mesh->tetrahedrons.end());
	

	// rebuild tet_mesh
	ReBuildTetrahehdronMesh();
}

Cutting::TetCutState Cutting::AnalyzeTetrahedronCutState(
	vec3& t0, vec3& t1, vec3& t2, vec3& t3,
	Plane& plane,
	vec3& q0, vec3& q1, vec3& q2, vec3& q3,
	TetCutInfo& cutInfo) {

	faceIntersectionCount = 0;
	edgeIntersectionCount = 0;

	CalculateTetrahedronFaceIntersections(t0, t1, t2, t3, plane, q0, q1, q2, q3, cutInfo);

	CalculateTetrahedronEdgeIntersections(t0, t1, t2, t3, plane, q0, q1, q2, q3, cutInfo);

	// std::cout << edgeIntersectionCount << " " << faceIntersectionCount << std::endl;

	// judge the cutting status based on the number of intersection points
	if (edgeIntersectionCount == 3 && faceIntersectionCount == 0) {
		return TetCutState::THREE_EDGE;
	}
	else if (edgeIntersectionCount == 4 && faceIntersectionCount == 0) {
		return TetCutState::FOUR_EDGE;
	}
	else if (edgeIntersectionCount == 1 && faceIntersectionCount == 2) {
		return TetCutState::ONE_EDGE_TWO_FACE;
	}
	else if (edgeIntersectionCount == 2 && faceIntersectionCount == 2) {
		return TetCutState::TWO_EDGE_TWO_FACE;
	}
	else if (edgeIntersectionCount == 3 && faceIntersectionCount == 2) {
		return TetCutState::THREE_EDGE_TWO_FACE;
	}

	return TetCutState::NONE;
}

void Cutting::CalculateTetrahedronFaceIntersections(
	vec3& t0, vec3& t1, vec3& t2, vec3& t3,
	Plane& plane,
	vec3& q0, vec3& q1, vec3& q2, vec3& q3,
	TetCutInfo& cutInfo) {

	// tetrahedron 4 faces
	std::vector<vec3> tetFaces{
		t0, t1, t2, // face 0 ABC code = 8
		t0, t3, t1, // face 1 ADB code = 4
		t0, t2, t3, // face 2 ACD code = 2
		t1, t3, t2  // face 3 BDC code = 1
	};

	// quad edges
	std::vector<std::pair<vec3, vec3>> quadEdges{ {q0, q1}, {q1, q2}, {q2, q3}, {q3, q0} };

	for (int i = 0; i < 4; ++i) {
		vec3 p = quadEdges[i].first;
		vec3 q = quadEdges[i].second;
		vec3 dir = (q - p).normalized();

		Ray ray = Ray(p, dir);
		real distance = 0.0;

		// for each all faces of the tetrahedron
		for (int j = 0; j < 4; ++j) {
			vec3 v0 = tetFaces[j * 3 + 0];
			vec3 v1 = tetFaces[j * 3 + 1];
			vec3 v2 = tetFaces[j * 3 + 2];

			// create a triangle plane
			Plane trianglePlane = Plane(v0, v1, v2);

			// calculate intersection point
			if (trianglePlane.RayCast(ray, distance)) {
				if (distance >= 0.0 && distance <= cutting_plane.GetPlaneSize()) {
					vec3 intersection = p + distance * dir;

					if (IsPointInTriangle(intersection, v0, v1, v2)) {
						

						bool isDuplicate = false;
						for (const auto& existingPoint : faceIntersectionPoints) {
							if ((intersection - existingPoint).norm() < EPSILON) {
								isDuplicate = true;
								break;
							}
						}

						if (!isDuplicate) {
							faceIntersectionCount++;
							
							cutInfo.fstate += 1 << (3 - j); // face encode

							// add to mesh
							mat4 modelInv = modelMatrix.inverse().cast<real>();
							vec4 localPoint = modelInv * vec4(intersection[0], intersection[1], intersection[2], 1.0); // world to local
							vec3 localPos = localPoint.head<3>();

							tet_mesh->positions.emplace_back(localPos);

							int fvIndex = AddTetrahehdronVertexWithMerge(localPos, true);
							cutInfo.fvIndices.emplace_back(fvIndex);

							faceIntersectionPoints.emplace_back(intersection);


							// for debug draw
							// facePoints.emplace_back(intersection.cast<float>() + vec3f(0.001, 0.001, 0.001), 0.008, vec3f(0.0, 0.0, 1.0));
						}
					}

				}

			}
		}

	}

}

void Cutting::CalculateTetrahedronEdgeIntersections(
	vec3& t0, vec3& t1, vec3& t2, vec3& t3,
	Plane& plane,
	vec3& q0, vec3& q1, vec3& q2, vec3& q3,
	TetCutInfo& cutInfo) {

	real d0 = plane.GetDistanceToPoint(t0);
	real d1 = plane.GetDistanceToPoint(t1);
	real d2 = plane.GetDistanceToPoint(t2);
	real d3 = plane.GetDistanceToPoint(t3);

	d0 = (std::abs(d0) < EPSILON ? 0.0 : d0);
	d1 = (std::abs(d1) < EPSILON ? 0.0 : d1);
	d2 = (std::abs(d2) < EPSILON ? 0.0 : d2);
	d3 = (std::abs(d3) < EPSILON ? 0.0 : d3);

	// add edge intersection points to array
	if (d0 * d1 < 0) { // AB (t0-t1)
		AddTetrahedronEdgeIntersection(t0, t1, plane, q0, q1, q2, q3, cutInfo, 32);
	}
	if (d2 * d0 < 0) { // CA (t2-t0)
		AddTetrahedronEdgeIntersection(t2, t0, plane, q0, q1, q2, q3, cutInfo, 16);
	}
	if (d0 * d3 < 0) { // AD (t0-t3)
		AddTetrahedronEdgeIntersection(t0, t3, plane, q0, q1, q2, q3, cutInfo, 8);
	}
	if (d1 * d2 < 0) { // BC (t1-t2)
		AddTetrahedronEdgeIntersection(t1, t2, plane, q0, q1, q2, q3, cutInfo, 4);
	}
	if (d3 * d1 < 0) { // DB (t3-t1)
		AddTetrahedronEdgeIntersection(t3, t1, plane, q0, q1, q2, q3, cutInfo, 2);
	}
	if (d2 * d3 < 0) { // CD (t2-t3)
		AddTetrahedronEdgeIntersection(t2, t3, plane, q0, q1, q2, q3, cutInfo, 1);
	}

}

void Cutting::AddTetrahedronEdgeIntersection(
	vec3& start, vec3& end,
	Plane& plane,
	vec3& q0, vec3& q1, vec3& q2, vec3& q3,
	TetCutInfo& cutInfo, 
	int edgeCode) {

	vec3 dir = end - start;
	real edgeLength = dir.norm();
	dir.normalize();

	Ray edgeRay = Ray(start, dir);
	real distance = 0.0;

	if (plane.RayCast(edgeRay, distance)) {
		// check whether the intersection point is within the range of the edge
		if (distance >= -EPSILON && distance <= edgeLength + EPSILON) {
			vec3 intersection = start + distance * dir;

			// check whether the intersection point is within the cutting plane quadrangle
			if (IsPointInQuad(intersection, q0, q1, q2, q3)) {

				bool isDuplicate = false;
				for (const auto& existingPoint : faceIntersectionPoints) {
					if ((intersection - existingPoint).norm() < EPSILON) {
						isDuplicate = true;
						break;
					}
				}

				//if (!isDuplicate) {
				//	for (const auto& existingPoint : edgeIntersectionPoints) {
				//		if ((intersection - existingPoint).norm() < EPSILON) {
				//			isDuplicate = true;
				//			break;
				//		}
				//	}
				//}

				if (!isDuplicate) {
					edgeIntersectionCount++;

					cutInfo.estate += edgeCode;

					mat4 modelInv = modelMatrix.inverse().cast<real>();

					const vec3 planeNormal = plane.normal;

					vec3 posSideWorld = intersection + planeNormal * cut_offset;
					vec4 posSideLocal = modelInv * vec4(posSideWorld[0], posSideWorld[1], posSideWorld[2], 1.0);
					int posSideIdx = AddTetrahehdronVertexWithMerge(posSideLocal.head<3>(), true);

					vec3 negSideWorld = intersection - planeNormal * cut_offset;
					vec4 negSideLocal = modelInv * vec4(negSideWorld[0], negSideWorld[1], negSideWorld[2], 1.0);
					int negSideIdx = AddTetrahehdronVertexWithMerge(negSideLocal.head<3>(), true);

					cutInfo.evSideIndices[edgeCode] = { posSideIdx, negSideIdx };

					edgeIntersectionPoints.emplace_back(intersection);




					// edgePoints.emplace_back(posSideWorld.cast<float>() + vec3f(0.001, 0.001, 0.001), 0.008, vec3f(1.0, 0.0, 0.0));
					// edgePoints.emplace_back(negSideWorld.cast<float>() + vec3f(0.001, 0.001, 0.001), 0.008, vec3f(0.0, 1.0, 0.0));
				}
			}
		}
	}

}

void Cutting::SubdivisionThreeEV(TetCutInfo& cutInfo, Plane& plane) {
	int v0 = cutInfo.origVerts[0];
	int v1 = cutInfo.origVerts[1];
	int v2 = cutInfo.origVerts[2];
	int v3 = cutInfo.origVerts[3];

	// vec3f p0 = (modelMatrix * vec4f(tet_mesh->positions[v0].x(), tet_mesh->positions[v0].y(), tet_mesh->positions[v0].z(), 1.0)).head<3>();
	// vec3f p1 = (modelMatrix * vec4f(tet_mesh->positions[v1].x(), tet_mesh->positions[v1].y(), tet_mesh->positions[v1].z(), 1.0)).head<3>();
	// vec3f p2 = (modelMatrix * vec4f(tet_mesh->positions[v2].x(), tet_mesh->positions[v2].y(), tet_mesh->positions[v2].z(), 1.0)).head<3>();
	// vec3f p3 = (modelMatrix * vec4f(tet_mesh->positions[v3].x(), tet_mesh->positions[v3].y(), tet_mesh->positions[v3].z(), 1.0)).head<3>();


	// edgePoints.emplace_back(p0, 0.008, vec3f(1.0, 0.0, 0.0));
	// edgePoints.emplace_back(p1, 0.008, vec3f(0.0, 1.0, 0.0));
	// edgePoints.emplace_back(p2, 0.008, vec3f(0.0, 0.0, 1.0));
	// edgePoints.emplace_back(p3, 0.008, vec3f(1.0, 1.0, 0.0));

	// std::cout << cutInfo.estate << " " << cutInfo.fstate << std::endl;

	// delete original tetrahedron indices flags
	tet_mesh->tetrahedrons[cutInfo.tetIndex] = int4(-1, -1, -1, -1);

	int ev0Pos = -1, ev0Neg = -1;
	int ev1Pos = -1, ev1Neg = -1;
	int ev2Pos = -1, ev2Neg = -1;

	if (cutInfo.estate == 56 && cutInfo.fstate == 0) { // AB AC AD (v0)
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[16].first;
		ev1Neg = cutInfo.evSideIndices[16].second;
		ev2Pos = cutInfo.evSideIndices[8].first;
		ev2Neg = cutInfo.evSideIndices[8].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		bool isV0Positive = v0Distance > EPSILON;


		if (isV0Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, ev1Pos, ev2Pos));
			

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v1, v2, ev2Neg));
			
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v2, ev1Neg, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v1, v2, v3));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, ev1Neg, ev2Neg));

			
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v1, v2, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v2, ev1Pos, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v1, v2, v3));
		}

	}
	else if (cutInfo.estate == 38 && cutInfo.fstate == 0) { // AB BC BD (v1)
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[4].first;
		ev1Neg = cutInfo.evSideIndices[4].second;
		ev2Pos = cutInfo.evSideIndices[2].first;
		ev2Neg = cutInfo.evSideIndices[2].second;

		vec3 localV1 = tet_mesh->positions[v1];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		bool isV1Positive = v1Distance > EPSILON;


		if (isV1Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev0Pos, ev1Pos, ev2Pos));


			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v0, v2, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v2, ev1Neg, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v0, v2, v3));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev0Neg, ev1Neg, ev2Neg));


			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v0, v2, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v2, ev1Pos, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v0, v2, v3));
		}

	}
	else if (cutInfo.estate == 21 && cutInfo.fstate == 0) { // AC BC CD (v2)
		ev0Pos = cutInfo.evSideIndices[16].first;
		ev0Neg = cutInfo.evSideIndices[16].second;
		ev1Pos = cutInfo.evSideIndices[4].first;
		ev1Neg = cutInfo.evSideIndices[4].second;
		ev2Pos = cutInfo.evSideIndices[1].first;
		ev2Neg = cutInfo.evSideIndices[1].second;

		vec3 localV2 = tet_mesh->positions[v2];
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV2Positive = v2Distance > EPSILON;


		if (isV2Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Pos, ev1Pos, ev2Pos));


			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v0, v1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v1, ev1Neg, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v0, v1, v3));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Neg, ev1Neg, ev2Neg));


			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v0, v1, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v1, ev1Pos, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v0, v1, v3));
		}

	}
	else if (cutInfo.estate == 11 && cutInfo.fstate == 0) { // AD BD CD (v3)
		ev0Pos = cutInfo.evSideIndices[8].first;
		ev0Neg = cutInfo.evSideIndices[8].second;
		ev1Pos = cutInfo.evSideIndices[2].first;
		ev1Neg = cutInfo.evSideIndices[2].second;
		ev2Pos = cutInfo.evSideIndices[1].first;
		ev2Neg = cutInfo.evSideIndices[1].second;

		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV3 = (modelMatrix.cast<real>() * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV3Positive = v3Distance > EPSILON;


		if (isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev0Pos, ev1Pos, ev2Pos));


			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v0, v1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v1, ev1Neg, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v0, v1, v2));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev0Neg, ev1Neg, ev2Neg));


			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v0, v1, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v1, ev1Pos, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v0, v1, v2));
		}

	}

}

void Cutting::SubdivisionFourEV(TetCutInfo& cutInfo, Plane& plane) {
	int v0 = cutInfo.origVerts[0];
	int v1 = cutInfo.origVerts[1];
	int v2 = cutInfo.origVerts[2];
	int v3 = cutInfo.origVerts[3];

	// delete original tetrahedron indices flags
	tet_mesh->tetrahedrons[cutInfo.tetIndex] = int4(-1, -1, -1, -1);

	int ev0Pos = -1, ev0Neg = -1;
	int ev1Pos = -1, ev1Neg = -1;
	int ev2Pos = -1, ev2Neg = -1;
	int ev3Pos = -1, ev3Neg = -1;

	//vec3f p0 = (modelMatrix * vec4f(tet_mesh->positions[v0].x(), tet_mesh->positions[v0].y(), tet_mesh->positions[v0].z(), 1.0)).head<3>();
	//vec3f p1 = (modelMatrix * vec4f(tet_mesh->positions[v1].x(), tet_mesh->positions[v1].y(), tet_mesh->positions[v1].z(), 1.0)).head<3>();
	//vec3f p2 = (modelMatrix * vec4f(tet_mesh->positions[v2].x(), tet_mesh->positions[v2].y(), tet_mesh->positions[v2].z(), 1.0)).head<3>();
	//vec3f p3 = (modelMatrix * vec4f(tet_mesh->positions[v3].x(), tet_mesh->positions[v3].y(), tet_mesh->positions[v3].z(), 1.0)).head<3>();


	//edgePoints.emplace_back(p0, 0.008, vec3f(1.0, 0.0, 0.0));
	//edgePoints.emplace_back(p1, 0.008, vec3f(0.0, 1.0, 0.0));
	//edgePoints.emplace_back(p2, 0.008, vec3f(0.0, 0.0, 1.0));
	//edgePoints.emplace_back(p3, 0.008, vec3f(1.0, 1.0, 0.0));

	//std::cout << cutInfo.estate << std::endl;

	if (cutInfo.estate == 51 && cutInfo.fstate == 0) { // AB AC BD CD (v0, v3)
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[16].first;
		ev1Neg = cutInfo.evSideIndices[16].second;
		ev2Pos = cutInfo.evSideIndices[2].first;
		ev2Neg = cutInfo.evSideIndices[2].second;
		ev3Pos = cutInfo.evSideIndices[1].first;
		ev3Neg = cutInfo.evSideIndices[1].second;

		mat4 model = modelMatrix.cast<real>();
		vec3 localV0 = tet_mesh->positions[v0];
		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV0 = (model * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		vec3 worldV3 = (model * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV0Positive = v0Distance > EPSILON;
		bool isV3Positive = v3Distance > EPSILON;


		if (isV0Positive && isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, ev1Pos, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev1Pos, ev3Pos, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v3, ev2Pos, ev3Pos));
			
			
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v1, ev1Neg, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, v2, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, ev3Neg, ev2Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, ev1Neg, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev1Neg, ev3Neg, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v3, ev2Neg, ev3Neg));


			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v1, ev1Pos, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, v2, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, ev3Pos, ev2Pos));
		}

	}
	else if (cutInfo.estate == 45 && cutInfo.fstate == 0) { // AB AD BC CD (v0, v2)
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[8].first;
		ev1Neg = cutInfo.evSideIndices[8].second;
		ev2Pos = cutInfo.evSideIndices[4].first;
		ev2Neg = cutInfo.evSideIndices[4].second;
		ev3Pos = cutInfo.evSideIndices[1].first;
		ev3Neg = cutInfo.evSideIndices[1].second;

		mat4 model = modelMatrix.cast<real>();
		vec3 localV1 = tet_mesh->positions[v1];
		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV1 = (model * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		vec3 worldV3 = (model * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV1Positive = v1Distance > EPSILON;
		bool isV3Positive = v3Distance > EPSILON;


		if (isV1Positive && isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v3, ev2Pos, ev3Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, ev2Pos, ev0Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, ev2Pos, v3));

			
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, ev2Neg, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev1Neg, ev2Neg, ev3Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v2, ev3Neg, ev2Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v3, ev2Neg, ev3Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, ev2Neg, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, ev2Neg, v3));

			
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, ev2Pos, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev1Pos, ev2Pos, ev3Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v2, ev3Pos, ev2Pos));
		}

	}
	else if (cutInfo.estate == 30 && cutInfo.fstate == 0) { // AC AD BC BD (v0, v1)
		ev0Pos = cutInfo.evSideIndices[16].first;
		ev0Neg = cutInfo.evSideIndices[16].second;
		ev1Pos = cutInfo.evSideIndices[8].first;
		ev1Neg = cutInfo.evSideIndices[8].second;
		ev2Pos = cutInfo.evSideIndices[4].first;
		ev2Neg = cutInfo.evSideIndices[4].second;
		ev3Pos = cutInfo.evSideIndices[2].first;
		ev3Neg = cutInfo.evSideIndices[2].second;

		mat4 model = modelMatrix.cast<real>();
		vec3 localV0 = tet_mesh->positions[v0];
		vec3 localV1 = tet_mesh->positions[v1];
		vec3 worldV0 = (model * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		vec3 worldV1 = (model * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		bool isV0Positive = v0Distance > EPSILON;
		bool isV1Positive = v1Distance > EPSILON;



		// vec3f p0 = (modelMatrix * vec4f(tet_mesh->positions[ev0Pos].x(), tet_mesh->positions[ev0Pos].y(), tet_mesh->positions[ev0Pos].z(), 1.0)).head<3>();
		// vec3f p1 = (modelMatrix * vec4f(tet_mesh->positions[ev1Pos].x(), tet_mesh->positions[ev1Pos].y(), tet_mesh->positions[ev1Pos].z(), 1.0)).head<3>();
		// vec3f p2 = (modelMatrix * vec4f(tet_mesh->positions[ev2Pos].x(), tet_mesh->positions[ev2Pos].y(), tet_mesh->positions[ev2Pos].z(), 1.0)).head<3>();
		// vec3f p3 = (modelMatrix * vec4f(tet_mesh->positions[ev3Pos].x(), tet_mesh->positions[ev3Pos].y(), tet_mesh->positions[ev3Pos].z(), 1.0)).head<3>();
		// edgePoints.emplace_back(p0, 0.008, vec3f(1.0, 0.0, 0.0));
		// edgePoints.emplace_back(p1, 0.008, vec3f(0.0, 1.0, 0.0));
		// edgePoints.emplace_back(p2, 0.008, vec3f(0.0, 0.0, 1.0));
		// edgePoints.emplace_back(p3, 0.008, vec3f(1.0, 1.0, 0.0));


		if (isV0Positive && isV1Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v1, v0, ev3Pos, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev3Pos, v0, ev1Pos, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v0, ev1Pos, ev0Pos));


			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v2, ev0Neg, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v3, ev0Neg, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v3, ev1Neg, ev3Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v1, v0, ev3Neg, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev3Neg, v0, ev1Neg, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v0, ev1Neg, ev0Neg));

			
			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v2, ev0Pos, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v3, ev0Pos, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v3, ev1Pos, ev3Pos));
		}

	}

}

void Cutting::SubdivisionOneEVTwoFV(TetCutInfo& cutInfo, Plane& plane) {
	int v0 = cutInfo.origVerts[0];
	int v1 = cutInfo.origVerts[1];
	int v2 = cutInfo.origVerts[2];
	int v3 = cutInfo.origVerts[3];

	// delete original tetrahedron indices flags
	tet_mesh->tetrahedrons[cutInfo.tetIndex] = int4(-1, -1, -1, -1);

	int fv0 = cutInfo.fvIndices[0], fv1 = cutInfo.fvIndices[1];

	int ev0Pos = -1, ev0Neg = -1;

	// std::cout << cutInfo.estate << " " << cutInfo.fstate << std::endl;

	if (cutInfo.estate == 32 && cutInfo.fstate == 12) { // edge: AB face: ABC ABD (v0)
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		bool isV0Positive = v0Distance > EPSILON;

		if (isV0Positive) {
			tet_mesh->tetrahedrons.emplace_back(v0, ev0Pos, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v0, v3, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v0, v2, v3, fv0);
			
			tet_mesh->tetrahedrons.emplace_back(ev0Neg, v1, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v1, v3, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v1, v2, v3);
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(v0, ev0Neg, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v0, v3, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v0, v2, v3, fv0);

			tet_mesh->tetrahedrons.emplace_back(ev0Pos, v1, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v1, v3, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v1, v2, v3);
		}

	}
	else if (cutInfo.estate == 16 && cutInfo.fstate == 10) { // edge: AC face: ABC ACD (v0)
		ev0Pos = cutInfo.evSideIndices[16].first;
		ev0Neg = cutInfo.evSideIndices[16].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		bool isV0Positive = v0Distance > EPSILON;

		if (isV0Positive) {
			tet_mesh->tetrahedrons.emplace_back(v0, ev0Pos, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v0, v1, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v0, v3, v1, fv1);

			tet_mesh->tetrahedrons.emplace_back(ev0Neg, v2, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(fv1, v2, v1, fv0);

			tet_mesh->tetrahedrons.emplace_back(fv1, v2, v3, v1);
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(v0, ev0Neg, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v0, v1, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v0, v3, v1, fv1);

			tet_mesh->tetrahedrons.emplace_back(ev0Pos, v2, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(fv1, v2, v1, fv0);

			tet_mesh->tetrahedrons.emplace_back(fv1, v2, v3, v1);
		}

	}
	else if (cutInfo.estate == 8 && cutInfo.fstate == 6) { // edge: AD face: ACD BCD (v0)
		ev0Pos = cutInfo.evSideIndices[8].first;
		ev0Neg = cutInfo.evSideIndices[8].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		bool isV0Positive = v0Distance > EPSILON;

		if (isV0Positive) {
			tet_mesh->tetrahedrons.emplace_back(v0, ev0Pos, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v0, v2, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v0, v1, v2, fv0);

			tet_mesh->tetrahedrons.emplace_back(ev0Neg, v3, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v2, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v1, v2);
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(v0, ev0Neg, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v0, v2, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v0, v1, v2, fv0);

			tet_mesh->tetrahedrons.emplace_back(ev0Pos, v3, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v2, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v1, v2);
		}

	}
	else if (cutInfo.estate == 4 && cutInfo.fstate == 9) { // edge: BC face: ABC BCD (v1)
		ev0Pos = cutInfo.evSideIndices[4].first;
		ev0Neg = cutInfo.evSideIndices[4].second;

		vec3 localV1 = tet_mesh->positions[v1];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		bool isV1Positive = v1Distance > EPSILON;

		if (isV1Positive) {
			tet_mesh->tetrahedrons.emplace_back(v1, ev0Pos, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v1, v3, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v1, v0, v3, fv0);

			tet_mesh->tetrahedrons.emplace_back(ev0Neg, v2, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v2, v3, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v2, v0, v3);
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(v1, ev0Neg, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v1, v3, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v1, v0, v3, fv0);

			tet_mesh->tetrahedrons.emplace_back(ev0Pos, v2, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v2, v3, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v2, v0, v3);
		}

	}
	else if (cutInfo.estate == 2 && cutInfo.fstate == 5) { // edge: BD face: ABD BCD (v1)
		ev0Pos = cutInfo.evSideIndices[2].first;
		ev0Neg = cutInfo.evSideIndices[2].second;

		vec3 localV1 = tet_mesh->positions[v1];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		bool isV1Positive = v1Distance > EPSILON;

		if (isV1Positive) {
			tet_mesh->tetrahedrons.emplace_back(v1, ev0Pos, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v1, v0, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v1, v2, v0, fv0);

			tet_mesh->tetrahedrons.emplace_back(ev0Neg, v3, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v2, v0);
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(v1, ev0Neg, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v1, v0, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v1, v2, v0, fv0);

			tet_mesh->tetrahedrons.emplace_back(ev0Pos, v3, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v2, v0);
		}

	}
	else if (cutInfo.estate == 1 && cutInfo.fstate == 3) { // edge: CD face: ACD BCD (v2)
		ev0Pos = cutInfo.evSideIndices[1].first;
		ev0Neg = cutInfo.evSideIndices[1].second;

		vec3 localV2 = tet_mesh->positions[v2];
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV2Positive = v2Distance > EPSILON;

		if (isV2Positive) {
			tet_mesh->tetrahedrons.emplace_back(v2, ev0Pos, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v2, v1, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v2, v0, v1, fv0);

			tet_mesh->tetrahedrons.emplace_back(ev0Neg, v3, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v1, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v0, v1);
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(v2, ev0Neg, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(v2, v1, fv1, fv0);

			tet_mesh->tetrahedrons.emplace_back(v2, v0, v1, fv0);

			tet_mesh->tetrahedrons.emplace_back(ev0Pos, v3, fv0, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v1, fv1);

			tet_mesh->tetrahedrons.emplace_back(fv0, v3, v0, v1);
		}

	}
}

void Cutting::SubdivisionTwoEVTwoFV(TetCutInfo& cutInfo, Plane& plane) {
	int v0 = cutInfo.origVerts[0];
	int v1 = cutInfo.origVerts[1];
	int v2 = cutInfo.origVerts[2];
	int v3 = cutInfo.origVerts[3];

	// delete original tetrahedron indices flags
	tet_mesh->tetrahedrons[cutInfo.tetIndex] = int4(-1, -1, -1, -1);

	int fv0 = cutInfo.fvIndices[0], fv1 = cutInfo.fvIndices[1];

	int ev0Pos = -1, ev0Neg = -1;
	int ev1Pos = -1, ev1Neg = -1;


	//vec3f p0 = (modelMatrix * vec4f(tet_mesh->positions[v0].x(), tet_mesh->positions[v0].y(), tet_mesh->positions[v0].z(), 1.0)).head<3>();
	//vec3f p1 = (modelMatrix * vec4f(tet_mesh->positions[v1].x(), tet_mesh->positions[v1].y(), tet_mesh->positions[v1].z(), 1.0)).head<3>();
	//vec3f p2 = (modelMatrix * vec4f(tet_mesh->positions[v2].x(), tet_mesh->positions[v2].y(), tet_mesh->positions[v2].z(), 1.0)).head<3>();
	//vec3f p3 = (modelMatrix * vec4f(tet_mesh->positions[v3].x(), tet_mesh->positions[v3].y(), tet_mesh->positions[v3].z(), 1.0)).head<3>();
	//edgePoints.emplace_back(p0, 0.008, vec3f(1.0, 0.0, 0.0));
	//edgePoints.emplace_back(p1, 0.008, vec3f(0.0, 1.0, 0.0));
	//edgePoints.emplace_back(p2, 0.008, vec3f(0.0, 0.0, 1.0));
	//edgePoints.emplace_back(p3, 0.008, vec3f(1.0, 1.0, 0.0));



	//std::cout << cutInfo.estate << " " << cutInfo.fstate << std::endl;

	if (cutInfo.estate == 48 && cutInfo.fstate == 6) { // edge: AB AC face: ABD ACD (v1, v2)
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[16].first;
		ev1Neg = cutInfo.evSideIndices[16].second;

		vec3 localV1 = tet_mesh->positions[v1];
		vec3 localV2 = tet_mesh->positions[v2];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV1Positive = v1Distance > EPSILON;
		bool isV2Positive = v2Distance > EPSILON;

		if (isV1Positive && isV2Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v1, v2, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v2, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v2, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, fv1, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v1, v2, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v3, fv0, fv1));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v1, v2, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v2, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v2, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, fv1, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v1, v2, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v3, fv0, fv1));
		}

	}
	else if (cutInfo.estate == 40 && cutInfo.fstate == 10) { // edge: AB AD face: ABC ACD (v1, v3)
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[8].first;
		ev1Neg = cutInfo.evSideIndices[8].second;

		vec3 localV1 = tet_mesh->positions[v1];
		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		vec3 worldV3 = (modelMatrix.cast<real>() * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV1Positive = v1Distance > EPSILON;
		bool isV3Positive = v3Distance > EPSILON;

		if (isV1Positive && isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v3, v1, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, fv0, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v1, fv0, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v3, v1, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev1Neg, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev1Neg, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v2, fv1, fv0));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v3, v1, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, fv0, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v1, fv0, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v3, v1, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev1Pos, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev1Pos, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v2, fv1, fv0));
		}

	}
	else if (cutInfo.estate == 36 && cutInfo.fstate == 5) { // edge: AB BC face: ABD BCD (v0, v2)
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[4].first;
		ev1Neg = cutInfo.evSideIndices[4].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 localV2 = tet_mesh->positions[v2];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV0Positive = v0Distance > EPSILON;
		bool isV2Positive = v2Distance > EPSILON;

		if (isV0Positive && isV2Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v2, v0, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v2, v3, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, v3, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, fv1, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev1Neg, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, v3, fv1, fv0));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v2, v0, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v2, v3, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, v3, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, fv1, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev1Pos, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, v3, fv1, fv0));
		}

	}
	else if (cutInfo.estate == 34 && cutInfo.fstate == 9) { // edge: AB BD face: ABC BCD (v0, v3)
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[2].first;
		ev1Neg = cutInfo.evSideIndices[2].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		vec3 worldV3 = (modelMatrix.cast<real>() * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV0Positive = v0Distance > EPSILON;
		bool isV3Positive = v3Distance > EPSILON;

		if (isV0Positive && isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, v3, ev0Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, v2, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v3, v2, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, fv0, ev0Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev0Neg, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, v2, fv0, fv1));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, v3, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, v2, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v3, v2, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, fv0, ev0Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev0Pos, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, v2, fv0, fv1));
		}

	}
	else if (cutInfo.estate == 24 && cutInfo.fstate == 12) { // edge: AC AD face: ABC ABD (v2, v3)
		ev0Pos = cutInfo.evSideIndices[16].first;
		ev0Neg = cutInfo.evSideIndices[16].second;
		ev1Pos = cutInfo.evSideIndices[8].first;
		ev1Neg = cutInfo.evSideIndices[8].second;

		vec3 localV2 = tet_mesh->positions[v2];
		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		vec3 worldV3 = (modelMatrix.cast<real>() * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV2Positive = v2Distance > EPSILON;
		bool isV3Positive = v3Distance > EPSILON;

		if (isV2Positive && isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v2, v3, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v3, fv1, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, v3, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v1, fv0, fv1));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v2, v3, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v3, fv1, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, v3, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v1, fv0, fv1));
		}

	}
	else if (cutInfo.estate == 20 && cutInfo.fstate == 3) { // edge: AC BC face: ACD BCD (v0, v1)
		ev0Pos = cutInfo.evSideIndices[16].first;
		ev0Neg = cutInfo.evSideIndices[16].second;
		ev1Pos = cutInfo.evSideIndices[4].first;
		ev1Neg = cutInfo.evSideIndices[4].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 localV1 = tet_mesh->positions[v1];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		bool isV0Positive = v0Distance > EPSILON;
		bool isV1Positive = v1Distance > EPSILON;

		if (isV0Positive && isV1Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v0, v1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v1, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v1, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v1, fv1, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, v1, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Neg, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Neg, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v3, fv0, fv1));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v0, v1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v1, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v1, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v1, fv1, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, v1, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Pos, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Pos, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v3, fv0, fv1));
		}

	}
	else if (cutInfo.estate == 17 && cutInfo.fstate == 9) { // edge: AC CD face: ABC BCD (v0, v3)
		ev0Pos = cutInfo.evSideIndices[16].first;
		ev0Neg = cutInfo.evSideIndices[16].second;
		ev1Pos = cutInfo.evSideIndices[1].first;
		ev1Neg = cutInfo.evSideIndices[1].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		vec3 worldV3 = (modelMatrix.cast<real>() * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV0Positive = v0Distance > EPSILON;
		bool isV3Positive = v3Distance > EPSILON;

		if (isV0Positive && isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v3, v0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, fv0, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v3, v0, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev1Neg, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev1Neg, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v1, fv1, fv0));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v3, v0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, fv0, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v3, v0, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev1Pos, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev1Pos, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v1, fv1, fv0));
		}

	}
	else if (cutInfo.estate == 10 && cutInfo.fstate == 3) { // edge: AD BD face: ACD BCD (v0, v1)
		ev0Pos = cutInfo.evSideIndices[8].first;
		ev0Neg = cutInfo.evSideIndices[8].second;
		ev1Pos = cutInfo.evSideIndices[2].first;
		ev1Neg = cutInfo.evSideIndices[2].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 localV1 = tet_mesh->positions[v1];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		bool isV0Positive = v0Distance > EPSILON;
		bool isV1Positive = v1Distance > EPSILON;

		if (isV0Positive && isV1Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, v0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, fv0, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, v2, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev1Neg, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v2, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev1Neg, ev0Neg, fv0));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, v0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, fv0, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, v2, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev1Pos, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v2, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev1Pos, ev0Pos, fv0));
		}

	}
	else if (cutInfo.estate == 9 && cutInfo.fstate == 5) { // edge: AD CD face: ABD BCD (v0, v2)
		ev0Pos = cutInfo.evSideIndices[8].first;
		ev0Neg = cutInfo.evSideIndices[8].second;
		ev1Pos = cutInfo.evSideIndices[1].first;
		ev1Neg = cutInfo.evSideIndices[1].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 localV2 = tet_mesh->positions[v2];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV0Positive = v0Distance > EPSILON;
		bool isV2Positive = v2Distance > EPSILON;

		if (isV0Positive && isV2Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v0, v2, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v2, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v2, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, fv1, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, v1, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev0Neg, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v1, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev0Neg, ev1Neg, fv1));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v0, v2, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v2, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v2, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, fv1, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, v1, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev0Pos, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v1, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev0Pos, ev1Pos, fv1));
		}

	}
	else if (cutInfo.estate == 6 && cutInfo.fstate == 12) { // edge: BC BD face: ABC ABD (v2, v3)
		ev0Pos = cutInfo.evSideIndices[4].first;
		ev0Neg = cutInfo.evSideIndices[4].second;
		ev1Pos = cutInfo.evSideIndices[2].first;
		ev1Neg = cutInfo.evSideIndices[2].second;

		vec3 localV2 = tet_mesh->positions[v2];
		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		vec3 worldV3 = (modelMatrix.cast<real>() * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV2Positive = v2Distance > EPSILON;
		bool isV3Positive = v3Distance > EPSILON;

		if (isV2Positive && isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v3, v2, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v3, v0, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v2, v0, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, fv1, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev1Neg, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, v0, fv1, fv0));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v3, v2, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v3, v0, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v2, v0, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, fv1, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev1Pos, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, v0, fv1, fv0));
		}

	}
	else if (cutInfo.estate == 5 && cutInfo.fstate == 10) { // edge: BC CD face: ABC BCD (v1, v3)
		ev0Pos = cutInfo.evSideIndices[4].first;
		ev0Neg = cutInfo.evSideIndices[4].second;
		ev1Pos = cutInfo.evSideIndices[1].first;
		ev1Neg = cutInfo.evSideIndices[1].second;

		vec3 localV1 = tet_mesh->positions[v1];
		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		vec3 worldV3 = (modelMatrix.cast<real>() * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV1Positive = v1Distance > EPSILON;
		bool isV3Positive = v3Distance > EPSILON;

		if (isV1Positive && isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v1, v3, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v3, fv1, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v1, v3, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Neg, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Neg, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v0, fv0, fv1));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v1, v3, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v3, fv1, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v1, v3, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Pos, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Pos, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v0, fv0, fv1));
		}

	}
	else if (cutInfo.estate == 3 && cutInfo.fstate == 6) { // edge: BD CD face: ABD ACD (v1, v2)
		ev0Pos = cutInfo.evSideIndices[2].first;
		ev0Neg = cutInfo.evSideIndices[2].second;
		ev1Pos = cutInfo.evSideIndices[1].first;
		ev1Neg = cutInfo.evSideIndices[1].second;

		vec3 localV1 = tet_mesh->positions[v1];
		vec3 localV2 = tet_mesh->positions[v2];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV1Positive = v1Distance > EPSILON;
		bool isV2Positive = v2Distance > EPSILON;

		// copy this code and paste it into any branch code segment for debugging
		//vec3f p0 = (modelMatrix * vec4f(tet_mesh->positions[ev0Pos].x(), tet_mesh->positions[ev0Pos].y(), tet_mesh->positions[ev0Pos].z(), 1.0)).head<3>();
		//vec3f p1 = (modelMatrix * vec4f(tet_mesh->positions[ev1Pos].x(), tet_mesh->positions[ev1Pos].y(), tet_mesh->positions[ev1Pos].z(), 1.0)).head<3>();
		//vec3f p2 = (modelMatrix * vec4f(tet_mesh->positions[fv0].x(), tet_mesh->positions[fv0].y(), tet_mesh->positions[fv0].z(), 1.0)).head<3>();
		//vec3f p3 = (modelMatrix * vec4f(tet_mesh->positions[fv1].x(), tet_mesh->positions[fv1].y(), tet_mesh->positions[fv1].z(), 1.0)).head<3>();
		//edgePoints.emplace_back(p0, 0.008, vec3f(1.0, 0.0, 0.0));
		//edgePoints.emplace_back(p1, 0.008, vec3f(0.0, 1.0, 0.0));
		//edgePoints.emplace_back(p2, 0.008, vec3f(0.0, 0.0, 1.0));
		//edgePoints.emplace_back(p3, 0.008, vec3f(1.0, 1.0, 0.0));

		if (isV1Positive && isV2Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, v1, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v1, fv0, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v2, v1, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev1Neg, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev1Neg, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v0, fv1, fv0));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, v1, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v1, fv0, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v2, v1, v0));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev1Pos, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev1Pos, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v0, fv1, fv0));
		}

	}

}

void Cutting::SubdivisionThreeEVTwoFV(TetCutInfo& cutInfo, Plane& plane) {
	int v0 = cutInfo.origVerts[0];
	int v1 = cutInfo.origVerts[1];
	int v2 = cutInfo.origVerts[2];
	int v3 = cutInfo.origVerts[3];

	// delete original tetrahedron indices flags
	tet_mesh->tetrahedrons[cutInfo.tetIndex] = int4(-1, -1, -1, -1);

	int fv0 = cutInfo.fvIndices[0], fv1 = cutInfo.fvIndices[1];

	int ev0Pos = -1, ev0Neg = -1;
	int ev1Pos = -1, ev1Neg = -1;
	int ev2Pos = -1, ev2Neg = -1;


	// vec3f p0 = (modelMatrix * vec4f(tet_mesh->positions[v0].x(), tet_mesh->positions[v0].y(), tet_mesh->positions[v0].z(), 1.0)).head<3>();
	// vec3f p1 = (modelMatrix * vec4f(tet_mesh->positions[v1].x(), tet_mesh->positions[v1].y(), tet_mesh->positions[v1].z(), 1.0)).head<3>();
	// vec3f p2 = (modelMatrix * vec4f(tet_mesh->positions[v2].x(), tet_mesh->positions[v2].y(), tet_mesh->positions[v2].z(), 1.0)).head<3>();
	// vec3f p3 = (modelMatrix * vec4f(tet_mesh->positions[v3].x(), tet_mesh->positions[v3].y(), tet_mesh->positions[v3].z(), 1.0)).head<3>();
	// edgePoints.emplace_back(p0, 0.008, vec3f(1.0, 0.0, 0.0));
	// edgePoints.emplace_back(p1, 0.008, vec3f(0.0, 1.0, 0.0));
	// edgePoints.emplace_back(p2, 0.008, vec3f(0.0, 0.0, 1.0));
	// edgePoints.emplace_back(p3, 0.008, vec3f(1.0, 1.0, 0.0));

	// std::cout << cutInfo.estate << " " << cutInfo.fstate << std::endl;

	if (cutInfo.estate == 50 && cutInfo.fstate == 3) { // edge: AB AC BD face: ACD BCD 
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[16].first;
		ev1Neg = cutInfo.evSideIndices[16].second;
		ev2Pos = cutInfo.evSideIndices[2].first;
		ev2Neg = cutInfo.evSideIndices[2].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		bool isV0Positive = v0Distance > EPSILON;
		
		if (isV0Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v3, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, v3, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v1, v2, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v2, fv1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v2, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, fv0, ev0Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v3, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, v3, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v1, v2, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v2, fv1, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v2, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, fv0, ev0Pos));
		}

	}
	else if (cutInfo.estate == 49 && cutInfo.fstate == 5) { // edge: AB AC CD face: ABD BCD
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[16].first;
		ev1Neg = cutInfo.evSideIndices[16].second;
		ev2Pos = cutInfo.evSideIndices[1].first;
		ev2Neg = cutInfo.evSideIndices[1].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		bool isV0Positive = v0Distance > EPSILON;

		if (isV0Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v3, fv0, ev1Pos));
			
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v3, fv1, ev2Pos));
			
			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v3, fv1, ev1Pos));
			
			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v1, fv1, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, fv0, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, fv1, fv0));
			
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, ev2Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, v2, ev2Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v3, fv0, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v3, fv1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v3, fv1, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v1, fv1, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, fv0, ev0Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, ev2Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, v2, ev2Pos));
		}

	}
	else if (cutInfo.estate == 44 && cutInfo.fstate == 3) { // edge: AB AD BC face: ACD BCD
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[8].first;
		ev1Neg = cutInfo.evSideIndices[8].second;
		ev2Pos = cutInfo.evSideIndices[4].first;
		ev2Neg = cutInfo.evSideIndices[4].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		bool isV0Positive = v0Distance > EPSILON;

		if (isV0Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, fv0, ev1Pos));
			
			tet_mesh->tetrahedrons.emplace_back(int4(v0, v2, fv0, ev0Pos));
			
			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, fv1, ev0Pos));
			
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v2, fv1, ev2Pos));
			
			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, v3, fv1));
			
			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v3, ev0Neg, fv0));
			
			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v3, ev0Neg, fv1));
			
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, ev2Neg, fv1));
			
			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, v1, ev2Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, fv0, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v2, fv0, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, fv1, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v2, fv1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, v3, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v3, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v3, ev0Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, ev2Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, v1, ev2Pos));
		}

	}
	else if (cutInfo.estate == 41 && cutInfo.fstate == 9) {
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[8].first;
		ev1Neg = cutInfo.evSideIndices[8].second;
		ev2Pos = cutInfo.evSideIndices[1].first;
		ev2Neg = cutInfo.evSideIndices[1].second;

		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV3 = (modelMatrix.cast<real>() * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV3Positive = v3Distance > EPSILON;

		if (isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev1Pos, ev2Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v1, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v1, fv0, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, v2, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, fv0, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v2, fv0, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v2, fv1, ev1Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev1Neg, ev2Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v1, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v1, fv0, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, v2, ev0Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, fv0, ev0Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v2, fv0, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v2, fv1, ev1Pos));
		}

	}
	else if (cutInfo.estate == 37 && cutInfo.fstate == 6) { // edge: AB BC CD face: ABD ACD
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[4].first;
		ev1Neg = cutInfo.evSideIndices[4].second;
		ev2Pos = cutInfo.evSideIndices[1].first;
		ev2Neg = cutInfo.evSideIndices[1].second;

		vec3 localV1 = tet_mesh->positions[v1];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		bool isV1Positive = v1Distance > EPSILON;

		if (isV1Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev0Pos, fv1, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, v3, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v3, ev2Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v3, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, v3, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, ev2Neg, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, fv1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, fv1, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v0, fv0, ev1Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev0Neg, fv1, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, v3, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v3, ev2Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v3, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, v3, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, ev2Pos, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, fv1, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, fv1, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v0, fv0, ev1Pos));
		}

	}
	else if (cutInfo.estate == 35 && cutInfo.fstate == 10) {
		ev0Pos = cutInfo.evSideIndices[32].first;
		ev0Neg = cutInfo.evSideIndices[32].second;
		ev1Pos = cutInfo.evSideIndices[2].first;
		ev1Neg = cutInfo.evSideIndices[2].second;
		ev2Pos = cutInfo.evSideIndices[1].first;
		ev2Neg = cutInfo.evSideIndices[1].second;

		vec3 localV1 = tet_mesh->positions[v1];
		vec3 worldV1 = (modelMatrix.cast<real>() * vec4(localV1.x(), localV1.y(), localV1.z(), 1.0)).head<3>();
		real v1Distance = plane.GetDistanceToPoint(worldV1);
		bool isV1Positive = v1Distance > EPSILON;

		if (isV1Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev0Pos, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, v2, fv0, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, fv1, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, fv1, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, fv1, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, fv0, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, ev2Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, v3, ev2Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v1, ev0Neg, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v1, v2, fv0, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, fv1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, fv1, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, fv1, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, fv0, ev0Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, ev2Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, v3, ev2Pos));
		}

	}
	else if (cutInfo.estate == 28 && cutInfo.fstate == 5) { // edge: AC AD BC face: ABD BCD
		ev0Pos = cutInfo.evSideIndices[16].first;
		ev0Neg = cutInfo.evSideIndices[16].second;
		ev1Pos = cutInfo.evSideIndices[8].first;
		ev1Neg = cutInfo.evSideIndices[8].second;
		ev2Pos = cutInfo.evSideIndices[4].first;
		ev2Neg = cutInfo.evSideIndices[4].second;

		// copy this code and paste it into any branch code segment for debugging
		// vec3f p0 = (modelMatrix * vec4f(tet_mesh->positions[ev0Pos].x(), tet_mesh->positions[ev0Pos].y(), tet_mesh->positions[ev0Pos].z(), 1.0)).head<3>();
		// vec3f p1 = (modelMatrix * vec4f(tet_mesh->positions[ev1Pos].x(), tet_mesh->positions[ev1Pos].y(), tet_mesh->positions[ev1Pos].z(), 1.0)).head<3>();
		// vec3f p2 = (modelMatrix * vec4f(tet_mesh->positions[ev2Pos].x(), tet_mesh->positions[ev2Pos].y(), tet_mesh->positions[ev2Pos].z(), 1.0)).head<3>();
		// vec3f p3 = (modelMatrix * vec4f(tet_mesh->positions[fv0].x(), tet_mesh->positions[fv0].y(), tet_mesh->positions[fv0].z(), 1.0)).head<3>();
		// vec3f p4 = (modelMatrix * vec4f(tet_mesh->positions[fv1].x(), tet_mesh->positions[fv1].y(), tet_mesh->positions[fv1].z(), 1.0)).head<3>();
		// edgePoints.emplace_back(p0, 0.008, vec3f(1.0, 0.0, 0.0));
		// edgePoints.emplace_back(p1, 0.008, vec3f(0.0, 1.0, 0.0));
		// edgePoints.emplace_back(p2, 0.008, vec3f(0.0, 0.0, 1.0));
		// edgePoints.emplace_back(p3, 0.008, vec3f(1.0, 1.0, 0.0));
		// edgePoints.emplace_back(p4, 0.008, vec3f(0.0, 1.0, 1.0));

		vec3 localV2 = tet_mesh->positions[v2];
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV2Positive = v2Distance > EPSILON;

		if (isV2Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Pos, ev2Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v3, ev0Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v3, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v1, v3, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v0, v1, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v1, fv0, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v1, fv0, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v1, fv1, ev0Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Neg, ev2Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v3, ev0Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v3, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v1, v3, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v0, v1, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v1, fv0, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v1, fv0, ev0Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v1, fv1, ev0Pos));
		}

	}
	else if (cutInfo.estate == 26 && cutInfo.fstate == 9) { // edge: AC AD BD face: ABC CBD
		ev0Pos = cutInfo.evSideIndices[16].first;
		ev0Neg = cutInfo.evSideIndices[16].second;
		ev1Pos = cutInfo.evSideIndices[8].first;
		ev1Neg = cutInfo.evSideIndices[8].second;
		ev2Pos = cutInfo.evSideIndices[2].first;
		ev2Neg = cutInfo.evSideIndices[2].second;

		vec3 localV0 = tet_mesh->positions[v0];
		vec3 worldV0 = (modelMatrix.cast<real>() * vec4(localV0.x(), localV0.y(), localV0.z(), 1.0)).head<3>();
		real v0Distance = plane.GetDistanceToPoint(worldV0);
		bool isV0Positive = v0Distance > EPSILON;

		if (isV0Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Pos, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v1, fv0, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, fv1, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v1, fv1, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, fv1, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, fv0, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, ev2Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v2, v3, ev2Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v0, ev0Neg, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(v0, v1, fv0, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, fv1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v1, fv1, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v2, fv1, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, fv0, ev0Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, ev2Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v2, v3, ev2Pos));
		}

	}
	else if (cutInfo.estate == 22 && cutInfo.fstate == 6) { // edge: AC BC BD face: ABD ACD
		ev0Pos = cutInfo.evSideIndices[16].first;
		ev0Neg = cutInfo.evSideIndices[16].second;
		ev1Pos = cutInfo.evSideIndices[4].first;
		ev1Neg = cutInfo.evSideIndices[4].second;
		ev2Pos = cutInfo.evSideIndices[2].first;
		ev2Neg = cutInfo.evSideIndices[2].second;

		vec3 localV2 = tet_mesh->positions[v2];
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV2Positive = v2Distance > EPSILON;

		if (isV2Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v2,  ev0Pos, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v3, fv1, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v3, fv0, ev1Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v3, fv0, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, fv0, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v0, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, ev2Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v0, v1, ev2Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v2, ev0Neg, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v3, fv1, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v3, fv0, ev1Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v3, fv0, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, fv0, v3));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v0, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, ev2Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v0, v1, ev2Pos));
		}
	
	}
	else if (cutInfo.estate == 19 && cutInfo.fstate == 12) { // edge: AC BD CD face: ABC ABD
		ev0Pos = cutInfo.evSideIndices[16].first;
		ev0Neg = cutInfo.evSideIndices[16].second;
		ev1Pos = cutInfo.evSideIndices[2].first;
		ev1Neg = cutInfo.evSideIndices[2].second;
		ev2Pos = cutInfo.evSideIndices[1].first;
		ev2Neg = cutInfo.evSideIndices[1].second;

		vec3 localV3 = tet_mesh->positions[v3];
		vec3 worldV3 = (modelMatrix.cast<real>() * vec4(localV3.x(), localV3.y(), localV3.z(), 1.0)).head<3>();
		real v3Distance = plane.GetDistanceToPoint(worldV3);
		bool isV3Positive = v3Distance > EPSILON;

		if (isV3Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev2Pos, ev1Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v0, ev2Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v0, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v0, ev0Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, fv0, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v1, ev0Neg, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, fv1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v1, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v1, fv0, ev0Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev2Neg, ev1Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v0, ev2Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v0, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v0, ev0Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, fv0, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v1, ev0Pos, v2));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, fv1, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v1, fv1, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v1, fv0, ev0Pos));
		}

	}
	else if (cutInfo.estate == 14 && cutInfo.fstate == 10) { // edge: AD BC BD face: ABC ACD
		ev0Pos = cutInfo.evSideIndices[8].first;
		ev0Neg = cutInfo.evSideIndices[8].second;
		ev1Pos = cutInfo.evSideIndices[4].first;
		ev1Neg = cutInfo.evSideIndices[4].second;
		ev2Pos = cutInfo.evSideIndices[2].first;
		ev2Neg = cutInfo.evSideIndices[2].second;

		vec3 localV2 = tet_mesh->positions[v2];
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV2Positive = v2Distance > EPSILON;

		if (isV2Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev0Pos, fv1, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v2, ev2Pos, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v2, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v2, ev1Pos, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, v2, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v0, ev1Neg, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Neg, v0, fv1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, fv0, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v0, fv0, ev1Neg));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v3, ev0Neg, fv1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(v3, v2, ev2Neg, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v2, fv0, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v2, ev1Neg, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, v2, fv0));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v0, ev1Pos, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev0Pos, v0, fv1, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv1, v0, fv0, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v0, fv0, ev1Pos));
		}

	}
	else if (cutInfo.estate == 13 && cutInfo.fstate == 12) { // edge: AD BC CD face: ABC ABD
		ev0Pos = cutInfo.evSideIndices[8].first;
		ev0Neg = cutInfo.evSideIndices[8].second;
		ev1Pos = cutInfo.evSideIndices[4].first;
		ev1Neg = cutInfo.evSideIndices[4].second;
		ev2Pos = cutInfo.evSideIndices[1].first;
		ev2Neg = cutInfo.evSideIndices[1].second;

		vec3 localV2 = tet_mesh->positions[v2];
		vec3 worldV2 = (modelMatrix.cast<real>() * vec4(localV2.x(), localV2.y(), localV2.z(), 1.0)).head<3>();
		real v2Distance = plane.GetDistanceToPoint(worldV2);
		bool isV2Positive = v2Distance > EPSILON;

		if (isV2Positive) {
			tet_mesh->tetrahedrons.emplace_back(int4(v2, fv0, ev1Pos, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v0,  fv0, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, fv1, ev2Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v0, fv1, ev0Pos));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, v1, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v3, ev0Neg, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, ev0Neg, fv1, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, fv1, fv0, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Neg, v1, ev2Neg, fv0));
		}
		else {
			tet_mesh->tetrahedrons.emplace_back(int4(v2, fv0, ev1Neg, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(v2, v0, fv0, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, fv1, ev2Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Neg, v0, fv1, ev0Neg));

			tet_mesh->tetrahedrons.emplace_back(int4(fv0, v0, v1, fv1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, v3, ev0Pos, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, ev0Pos, fv1, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev2Pos, fv1, fv0, v1));

			tet_mesh->tetrahedrons.emplace_back(int4(ev1Pos, v1, ev2Pos, fv0));
		}

	}

}

void Cutting::ReBuildTetrahehdronMesh() {
	// rebuild topology mesh
	TetRender::GenerateTopology(*tet_mesh);

	TetRender::ComputeTetAdjacency(*tet_mesh);

	// recalculate the propertices of the tet_mesh
	TetRender::InitializePhysicsProperties(*tet_mesh);
	TetRender::ComputeTetProperties(*tet_mesh);

}