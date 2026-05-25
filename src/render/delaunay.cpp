#include "delaunay.h"

#include <set>

bool Delaunay::Triangulate(ObjMesh& mesh, const std::vector<int>& loopIndices, const vec3& planeNormal) {
    if (loopIndices.size() < 3) return false;

    // construct a local coordinate system (3D -> 2D projection)
    vec3 zAxis = planeNormal.normalized();
    vec3 xAxis;
    if (std::abs(zAxis.x()) < 0.9) xAxis = vec3(1, 0, 0).cross(zAxis).normalized();
    else xAxis = vec3(0, 1, 0).cross(zAxis).normalized();
    vec3 yAxis = zAxis.cross(xAxis).normalized();

    std::vector<Vertex2D> vertices;
    std::vector<vec2> boundaryPolygon;

    // calculate center
    vec3 center3D = vec3::Zero();
    for (int idx : loopIndices) center3D += mesh.vertices[idx];
    center3D /= (real)loopIndices.size();

    real minX = EPSILON, maxX = -EPSILON, minY = EPSILON, maxY = -EPSILON;

    for (int idx : loopIndices) {
        vec3 relativePos = mesh.vertices[idx] - center3D;

        // project onto a 2D plane
        vec2 pos2D(relativePos.dot(xAxis), relativePos.dot(yAxis));

        vertices.push_back({ pos2D, idx });
        boundaryPolygon.push_back(pos2D);

        // update bounding box
        if (pos2D.x() < minX) minX = pos2D.x();
        if (pos2D.x() > maxX) maxX = pos2D.x();
        if (pos2D.y() < minY) minY = pos2D.y();
        if (pos2D.y() > maxY) maxY = pos2D.y();
    }

    // constructing the Super Triangle
    real dx = maxX - minX;
    real dy = maxY - minY;
    real deltaMax = std::max(dx, dy);
    if (deltaMax < EPSILON) deltaMax = 1.0;

    vec2 mid((minX + maxX) / 2.0, (minY + maxY) / 2.0);

    // add 3 virtual vertices of the super triangle (located at the end of the vertices array)
    vertices.push_back({ vec2(mid.x() - 20 * deltaMax, mid.y() - deltaMax), -1 });
    vertices.push_back({ vec2(mid.x(), mid.y() + 20 * deltaMax), -1 });
    vertices.push_back({ vec2(mid.x() + 20 * deltaMax, mid.y() - deltaMax), -1 });

    std::vector<Triangle> triangles;
    int nVerts = vertices.size();
    // initially contains a super triangle
    triangles.push_back({ nVerts - 3, nVerts - 2, nVerts - 1 });

    // Bowyer-Watson incremental triangulation algorithm
    int originalCount = loopIndices.size();

    for (int i = 0; i < originalCount; ++i) {
        std::vector<Edge> polygon;

        // find all triangles (Bad Triangles) whose circumcircle contains the current point i
        for (auto& tri : triangles) {
            if (IsPointInsideCircumcircle(vertices[i].pos,
                vertices[tri.p1].pos,
                vertices[tri.p2].pos,
                vertices[tri.p3].pos)) {
                tri.isBad = true;
            }
        }

        // find the cavity boundary formed by bad triangles (edges that appear only once are boundaries)
        for (int j = 0; j < triangles.size(); ++j) {
            if (!triangles[j].isBad) continue;

            Edge edges[3] = {
                {triangles[j].p1, triangles[j].p2},
                {triangles[j].p2, triangles[j].p3},
                {triangles[j].p3, triangles[j].p1}
            };

            for (const auto& edge : edges) {
                bool shared = false;
                for (int k = 0; k < triangles.size(); ++k) {
                    if (j == k) continue;
                    if (!triangles[k].isBad) continue;

                    Edge otherEdges[3] = {
                        {triangles[k].p1, triangles[k].p2},
                        {triangles[k].p2, triangles[k].p3},
                        {triangles[k].p3, triangles[k].p1}
                    };

                    for (const auto& oe : otherEdges) {
                        if (edge == oe) {
                            shared = true; break;
                        }
                    }
                    if (shared) break;
                }
                if (!shared) {
                    polygon.push_back(edge);
                }
            }
        }

        // remove bad triangles
        triangles.erase(std::remove_if(triangles.begin(), triangles.end(),
            [](const Triangle& t) { return t.isBad; }), triangles.end());

        // reconnect the current point to the boundary
        for (const auto& edge : polygon) {
            triangles.push_back({ edge.p1, edge.p2, i });
        }
    }

    // establish boundary edge set
    std::set<std::pair<int, int>> boundaryEdges;
    for (size_t i = 0; i < loopIndices.size(); ++i) {
        int v1 = loopIndices[i];
        int v2 = loopIndices[(i + 1) % loopIndices.size()]; // end to end
        if (v1 > v2) std::swap(v1, v2);
        boundaryEdges.insert({ v1, v2 });
    }







        

    // filtering and padding
    int addedCount = 0;
    for (const auto& t : triangles) {
        // remove triangles connected to the vertices of the super triangle
        if (t.p1 >= originalCount || t.p2 >= originalCount || t.p3 >= originalCount)
            continue;

        // obtain the 2D coordinates of the vertices of a triangle
        vec2 p1_2d = vertices[t.p1].pos;
        vec2 p2_2d = vertices[t.p2].pos;
        vec2 p3_2d = vertices[t.p3].pos;

        // center of gravity check
        vec2 centroid = (p1_2d + p2_2d + p3_2d) / 3.0;
        if (!IsPointInPolygon(centroid, boundaryPolygon)) {
            continue;
        }

        // check whether the center of gravity is within the original polygon
        // if the center of gravity is outside the polygon, it indicates that the triangle is located at the opening of the C-shape and must be discarded
        if (IsPointInPolygon(centroid, boundaryPolygon)) {

            // obtain the original 3D index of the triangle's vertices
            int idx1 = vertices[t.p1].originalIndex;
            int idx2 = vertices[t.p2].originalIndex;
            int idx3 = vertices[t.p3].originalIndex;

            // define three edges (geometry is composed of pos from Vertex2D, and topology is composed of originalIndex)
            struct EdgeCheck { int idA, idB; vec2 posA, posB; };
            EdgeCheck edgesToCheck[3] = {
                {idx1, idx2, p1_2d, p2_2d},
                {idx2, idx3, p2_2d, p3_2d},
                {idx3, idx1, p3_2d, p1_2d}
            };

            bool isTriangleValid = true;

            for (const auto& edge : edgesToCheck) {
                // construct an ordered Pair for querying
                int u = edge.idA;
                int v = edge.idB;
                if (u > v) std::swap(u, v);

                // check whether it is a boundary edge
                // if it cannot be found in boundaryEdges, it indicates that this is an "internal diagonal" generated by Delaunay
                if (boundaryEdges.find({ u, v }) == boundaryEdges.end()) {

                    // this is an internal edge, and its midpoint must be within the polygon
                    vec2 midPoint = (edge.posA + edge.posB) * 0.5;

                    // if the midpoint is outside, it indicates that this edge "spans" the air
                    if (!IsPointInPolygon(midPoint, boundaryPolygon)) {
                        isTriangleValid = false;
                        break; // if even one side is illegal, the entire triangle is illegal
                    }
                }
            }

            if (!isTriangleValid) continue; // discard the triangle

            // ensure that the normal direction is consistent with the tangent plane normal
            vec3 v1 = mesh.vertices[idx1];
            vec3 v2 = mesh.vertices[idx2];
            vec3 v3 = mesh.vertices[idx3];

            vec3 triNormal = (v2 - v1).cross(v3 - v1);
            if (triNormal.norm() < EPSILON) continue; // prevent degeneration
            triNormal.normalize();

            // determine the vertex order based on the normal direction
            if (triNormal.dot(planeNormal) > 0) {
                mesh.triangles.emplace_back(idx1);
                mesh.triangles.emplace_back(idx2);
                mesh.triangles.emplace_back(idx3);
            }
            else {
                mesh.triangles.emplace_back(idx1);
                mesh.triangles.emplace_back(idx3);
                mesh.triangles.emplace_back(idx2);
            }
            addedCount += 3;
        }
    }

    mesh.subMeshes[0].indexCount += addedCount;
    return addedCount > 0;
}


bool Delaunay::IsPointInsideCircumcircle(const vec2& p, const vec2& a, const vec2& b, const vec2& c) {
real D = 2.0 * (a.x() * (b.y() - c.y()) + b.x() * (c.y() - a.y()) + c.x() * (a.y() - b.y()));
    if (std::abs(D) < EPSILON) return false; // collinear

    real Ux = ((a.x() * a.x() + a.y() * a.y()) * (b.y() - c.y()) +
               (b.x() * b.x() + b.y() * b.y()) * (c.y() - a.y()) +
               (c.x() * c.x() + c.y() * c.y()) * (a.y() - b.y())) / D;

    real Uy = ((a.x() * a.x() + a.y() * a.y()) * (c.x() - b.x()) +
               (b.x() * b.x() + b.y() * b.y()) * (a.x() - c.x()) +
               (c.x() * c.x() + c.y() * c.y()) * (b.x() - a.x())) / D;

    vec2 center(Ux, Uy);
    real radiusSq = (center - a).squaredNorm();
    real distSq = (center - p).squaredNorm();

    return distSq <= radiusSq - 1e-6; // slightly contract to avoid shaking during circular motion
}

real PointToSegmentDistanceSq(const vec2& p, const vec2& a, const vec2& b) {
    vec2 ab = b - a;
    real lenSq = ab.squaredNorm();
    if (lenSq < EPSILON) return (p - a).squaredNorm(); // a ºÍ b ÖØºÏ

    // projection parameter t
    real t = (p - a).dot(ab) / lenSq;
    
    // constrain t to be within the interval [0, 1] (within the line segment)
    if (t < 0.0) t = 0.0;
    else if (t > 1.0) t = 1.0;

    vec2 closest = a + ab * t;
    return (p - closest).squaredNorm();
}

bool Delaunay::IsPointInPolygon(const vec2& point, const std::vector<vec2>& polygonBoundary) {
    // coundary tolerance detection (Robustness Pass)
    // if a point is very close to any boundary edge, it is directly considered to be within the polygon
    const real BOUNDARY_EPSILON_SQ = 1e-16;

    size_t count = polygonBoundary.size();
    for (size_t i = 0; i < count; ++i) {
        vec2 p1 = polygonBoundary[i];
        vec2 p2 = polygonBoundary[(i + 1) % count];
        
        if (PointToSegmentDistanceSq(point, p1, p2) < BOUNDARY_EPSILON_SQ) {
            return true; // just on the border, it is counted as internal
        }
    }

    // ray casting
    bool inside = false;
    int j = count - 1;
    for (int i = 0; i < count; j = i++) {
        if (((polygonBoundary[i].y() > point.y()) != (polygonBoundary[j].y() > point.y())) &&
            (point.x() < (polygonBoundary[j].x() - polygonBoundary[i].x()) * (point.y() - polygonBoundary[i].y()) /
                (polygonBoundary[j].y() - polygonBoundary[i].y()) + polygonBoundary[i].x())) {
            inside = !inside;
        }
    }
    return inside;
}