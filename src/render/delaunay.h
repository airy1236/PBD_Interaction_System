#ifndef __DELAUNAY_H__
#define __DELAUNAY_H__

#include "../common/common.h"
#include "mesh.h"  

class Delaunay {
public:
    static bool Triangulate(ObjMesh& mesh, const std::vector<int>& loopIndices, const vec3& planeNormal);

private:
    struct Vertex2D {
        vec2 pos;
        int originalIndex;
    };

    struct Triangle {
        int p1, p2, p3;
        bool isBad = false;
    };

    struct Edge {
        int p1, p2;
        bool operator==(const Edge& other) const {
            return (p1 == other.p1 && p2 == other.p2) || (p1 == other.p2 && p2 == other.p1);
        }
    };

    // determine whether a point lies within the circumcircle of a triangle
    static bool IsPointInsideCircumcircle(const vec2& p, const vec2& a, const vec2& b, const vec2& c);

    // determine whether a point is inside a polygon (used to eliminate triangles outside the concave facet)
    static bool IsPointInPolygon(const vec2& point, const std::vector<vec2>& polygonBoundary);
};

#endif