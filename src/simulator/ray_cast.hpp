#ifndef __RAY_CAST_HPP__
#define __RAY_CAST_HPP__

#include "../common/common.h"
#include "../render/camera.h"

class Ray {
public:
    vec3 origin;
    vec3 direction;

    Ray() = default;

    Ray(const vec3& origin, const vec3& direction)
        : origin(origin), direction(direction.normalized()) {
    }

    // get a point on the ray
    vec3 GetPoint(real distance) const {
        return origin + direction * distance;
    }

    static Ray ScreenPointToRay(Camera& camera , const double& xpos, const double& ypos, const int& window_width, const int& window_height) {
        const mat4f projection_inv = camera.GetProjectionMatrix().inverse();
        const mat4f view_inv = camera.GetViewMatrix().inverse();

        // normalize to [-1, 1]
        float x = (2.0f * xpos) / window_width - 1.0f;
        float y = 1.0f - (2.0f * ypos) / window_height;

        vec4f rayClip = vec4f(x, y, -1.0, 1.0);

        vec3 camera_pos = camera.GetPosition().cast<real>();

        // transform to camera space
        vec4f rayEye = projection_inv * rayClip;
        rayEye = vec4f(rayEye.x(), rayEye.y(), -1.0, 0.0);

        // transform to world space
        vec4f rayWorld4 = view_inv * rayEye;

        vec3 ray_dir = rayWorld4.head<3>().normalized().cast<real>();

        return Ray(camera_pos, ray_dir);
    }
};

class Plane {
public:
    vec3 normal;
    real distance;

    vec3 center;
    vec3 right;
    vec3 up;

    Plane() : normal(vec3::Zero()), distance(0.0), center(vec3::Zero()), right(vec3::Zero()), up(vec3::Zero()) {}

    // normal and 1 point
    Plane(const vec3& normal, const vec3& point)
        : normal(normal.normalized()), distance(normal.dot(point)) {
        center = point;
        InitPlaneBasis();
    }

    // 3 point
    Plane(const vec3& p0, const vec3& p1, const vec3& p2) {
        vec3 v1 = p1 - p0;
        vec3 v2 = p2 - p0;
        normal = v1.cross(v2).normalized();
        distance = normal.dot(p0);
    }

    bool IsFrontFacing(const vec3& point) const {
        return normal.dot(point) > distance;
    }

    // signed distance
    real GetDistanceToPoint(const vec3& point) const {

        return normal.dot(point) - distance;
    }

    bool RayCast(Ray ray, real& enter) {
        real num = ray.direction.dot(normal);
        real num2 =  distance - ray.origin.dot(normal);
        if (abs(num) < 1e-8) {
            enter = 0.0;
            return false;
        }
        enter = num2 / num;
        return enter > 0.0;
    }

    void InitPlaneBasis() {
        vec3 default_up = vec3(0.0, 1.0, 0.0);
        if (fabs(normal.dot(default_up)) > 0.999f) {
            default_up = vec3(1.0, 0.0, 0.0);
        }

        right = normal.cross(default_up).normalized();
        up = right.cross(normal).normalized();
    }

    void CalculatePlaneCorners(float planeSize, vec3& q0, vec3& q1, vec3& q2, vec3& q3) const {
        float halfSize = planeSize * 0.5f;
        q0 = center - right * halfSize - up * halfSize;
        q1 = center + right * halfSize - up * halfSize;
        q2 = center + right * halfSize + up * halfSize;
        q3 = center - right * halfSize + up * halfSize;
    }

};

#endif