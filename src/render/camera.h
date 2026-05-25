#ifndef __CAMERA_H__
#define __CAMERA_H__

#include "../common/common.h"
#include "../common/transform.hpp"
#include "../application/input.h"

class Camera {
    REFLECT_FRIEND
public:
    enum class ProjectionType {
        Perspective,
        Orthographic
    };

    // move action
    static const std::string ACTION_MOVE_FORWARD;
    static const std::string ACTION_MOVE_BACKWARD;
    static const std::string ACTION_MOVE_LEFT;
    static const std::string ACTION_MOVE_RIGHT;
    static const std::string ACTION_MOVE_UP;
    static const std::string ACTION_MOVE_DOWN;

    Camera() : 
        position(vec3f(0, 0, 5)), 
        target(vec3f::Zero()), 
        up(vec3f::UnitY()),
        projectionType(ProjectionType::Perspective),
        fov(45.0f * PI / 180.0f),
        aspect(16.0f / 9.0f),
        near(0.1f),
        far(100.0f),
        orthoSize(5.0f),
        dirty(true),
        movementSpeed(5.0f),
        mouseSensitivity(0.005f),
        scrollSensitivity(1.0f),
        isMouseRotating(false),
        lastMouseX(0.0),
        lastMouseY(0.0),
        verticalRotLimit(89.0f * PI / 180.0f) {}

    // camera move
    void Move(const vec3f& delta) {
        position += delta;
        dirty = true;
    }

    // orbit around target
    void Orbit(float horizontal, float vertical, float distance);

    /// <summary>
    /// process input function
    /// </summary>
    // keyboard input
    void ProcessInput(const Input& input, float deltaTime);

    // mouse move
    void ProcessMouseMovement(double xpos, double ypos);

    // mouse button
    void ProcessMouseButton(int button, int action, int mods);
    // mouse scroll
    void ProcessMouseScroll(double xoffset, double yoffset);

    /// <summary>
    /// help function
    /// </summary>
    void SetPerspective(float fovRadians, float aspectRatio, float nearPlane, float farPlane) {
        projectionType = ProjectionType::Perspective;
        fov = fovRadians;
        aspect = aspectRatio;
        near = nearPlane;
        far = farPlane;
        dirty = true;
    }
    void SetProjection(mat4f proj) {
        projectionMatrix = proj;
    }
    void SetOrthographic(float size, float aspectRatio, float nearPlane, float farPlane) {
        projectionType = ProjectionType::Orthographic;
        orthoSize = size;
        aspect = aspectRatio;
        near = nearPlane;
        far = farPlane;
        dirty = true;
    }
    // set look at direction and target
    void SetLookAt(const vec3f& pos, const vec3f& targ, const vec3f& u = vec3f::UnitY()) {
        position = pos;
        target = targ;
        up = u.normalized();
        dirty = true;
    }

    void SetMovementSpeed(float speed) { 
        movementSpeed = speed; 
    }
    void SetMouseSensitivity(float sensitivity) { 
        mouseSensitivity = sensitivity; 
    }

    const mat4f& GetViewMatrix() {
        if (dirty) {
            UpdateMatrices();
            dirty = false;
        }
        return viewMatrix;
    }
    const mat4f& GetProjectionMatrix() {
        if (dirty) {
            UpdateMatrices();
            dirty = false;
        }
        return projectionMatrix;
    }
    const vec3f& GetPosition() const { return position; }
    const vec3f& GetTarget() const { return target; }
    const vec3f& GetUp() const { return up; }
    vec3f GetDirection() const {return (target - position).normalized();}

private:
    vec3f position;
    vec3f target;
    vec3f up;

    ProjectionType projectionType;
    float fov;          // fov (radians)
    float aspect;       // aspect ratio (width / height)
    float near;         // near plane
    float far;          // far plane
    float orthoSize;    // orthographic size

    mat4f viewMatrix;
    mat4f projectionMatrix;
    bool dirty;

    // input parameters
    float movementSpeed;        // movement speed
    float mouseSensitivity;     // mouse sensitivity
    float scrollSensitivity;    // scroll Sensitivity
    bool isMouseRotating;       // is mouse right button rotate
    double lastMouseX;          // last frame mouse position x
    double lastMouseY;          // last frame mouse position y
    float verticalRotLimit;     // vertical rotate limit(avoid camera transpose)


    void UpdateMatrices();

};

// reflection register
REFLECT_ENUM_BEGIN(Camera::ProjectionType)
    REFLECT_ENUM_VALUE(Perspective)
    REFLECT_ENUM_VALUE(Orthographic)
REFLECT_ENUM_END()

REFLECT_BEGIN(Camera)
    //REFLECT_STATIC_FIELD(ACTION_MOVE_FORWARD, Reflection::Meta::ReadOnly())
    //REFLECT_STATIC_FIELD(ACTION_MOVE_BACKWARD, Reflection::Meta::ReadOnly())
    //REFLECT_STATIC_FIELD(ACTION_MOVE_LEFT, Reflection::Meta::ReadOnly())
    //REFLECT_STATIC_FIELD(ACTION_MOVE_RIGHT, Reflection::Meta::ReadOnly())
    //REFLECT_STATIC_FIELD(ACTION_MOVE_UP, Reflection::Meta::ReadOnly())
    //REFLECT_STATIC_FIELD(ACTION_MOVE_DOWN, Reflection::Meta::ReadOnly())

    REFLECT_FIELD(projectionType, Reflection::Meta::Hidden())
    REFLECT_FIELD(fov, Reflection::Meta::Range(0.01f, 3.14f), Reflection::Meta::Tooltip("Field of View in Radians"))
    REFLECT_FIELD(aspect)
    REFLECT_FIELD(near)
    REFLECT_FIELD(far)
    REFLECT_FIELD(orthoSize)
    REFLECT_FIELD(movementSpeed)
    REFLECT_FIELD(mouseSensitivity)
    REFLECT_FIELD(scrollSensitivity)
    REFLECT_FIELD(verticalRotLimit)

    REFLECT_FIELD(dirty, Reflection::Meta::ReadOnly())
    REFLECT_FIELD(isMouseRotating, Reflection::Meta::ReadOnly())
    REFLECT_FIELD(lastMouseX, Reflection::Meta::ReadOnly())
    REFLECT_FIELD(lastMouseY, Reflection::Meta::ReadOnly())

    //REFLECT_METHOD(Move)
    //REFLECT_METHOD(Orbit)
    //REFLECT_METHOD(ProcessInput)
    //REFLECT_METHOD(ProcessMouseMovement)
    //REFLECT_METHOD(ProcessMouseButton)
    //REFLECT_METHOD(ProcessMouseScroll)
    //REFLECT_METHOD(SetPerspective)
    //REFLECT_METHOD(SetOrthographic)
    //REFLECT_METHOD(SetLookAt)
    //REFLECT_METHOD(SetMovementSpeed)
    //REFLECT_METHOD(SetMouseSensitivity)
    //REFLECT_METHOD(GetViewMatrix)
    //REFLECT_METHOD(GetProjectionMatrix)
    //REFLECT_METHOD(UpdateMatrices)

    REFLECT_PROPERTY(viewDir, GetDirection, Reflection::Meta::Tooltip("Calculated View Direction"))
    REFLECT_PROPERTY(pos, GetPosition)
    REFLECT_PROPERTY(target, GetTarget)
    REFLECT_PROPERTY(up, GetUp)
REFLECT_END()

#endif