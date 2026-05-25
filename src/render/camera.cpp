#include "camera.h"

#include "../application/window.h"

const std::string Camera::ACTION_MOVE_FORWARD =   "move_forward";
const std::string Camera::ACTION_MOVE_BACKWARD =  "move_backward";
const std::string Camera::ACTION_MOVE_LEFT =      "move_left";
const std::string Camera::ACTION_MOVE_RIGHT =     "move_right";
const std::string Camera::ACTION_MOVE_UP =        "move_up";
const std::string Camera::ACTION_MOVE_DOWN =      "move_down";

void Camera::Orbit(float horizontal, float vertical, float distance) {
    // calculate new position
    Eigen::Vector3f direction = (position - target).normalized();

    // axis y
    Eigen::Matrix3f horizRot = Eigen::AngleAxisf(horizontal, up).matrix();
    direction = horizRot * direction;

    // calculate right vector
    vec3f right = direction.cross(up).normalized();

    // axis right vector
    mat3f vertRot = Eigen::AngleAxisf(vertical, right).matrix();
    direction = vertRot * direction;

    // update position
    position = target + direction * distance;

    // update up vector
    up = right.cross(direction).normalized();

    dirty = true;
}

void Camera::ProcessInput(const Input& input, float deltaTime) {
    double xpos, ypos, zpos;
    input.GetMousePosition(xpos, ypos, zpos);
    if (xpos > 0 && xpos < VIEWPORT_WIDTH && ypos > 0 && ypos < VIEWPORT_HEIGHT) {
        float speed = movementSpeed * deltaTime;
        vec3f forward = GetDirection();               // target
        vec3f right = forward.cross(up).normalized(); // right
        vec3f upWorld = up.normalized();              // up

        // bind move action
        if (input.IsActionTriggered(ACTION_MOVE_FORWARD)) {
            Move(forward * speed);
        }
        if (input.IsActionTriggered(ACTION_MOVE_BACKWARD)) {
            Move(-forward * speed);
        }
        if (input.IsActionTriggered(ACTION_MOVE_LEFT)) {
            Move(-right * speed);
        }
        if (input.IsActionTriggered(ACTION_MOVE_RIGHT)) {
            Move(right * speed);
        }
        if (input.IsActionTriggered(ACTION_MOVE_UP)) {
            Move(upWorld * speed);
        }
        if (input.IsActionTriggered(ACTION_MOVE_DOWN)) {
            Move(-upWorld * speed);
        }

        // update target
        target = position + forward;
    }
}

void Camera::ProcessMouseMovement(double xpos, double ypos) {
    if (xpos > 0 && xpos < VIEWPORT_WIDTH && ypos > 0 && ypos < VIEWPORT_HEIGHT) {

        if (!isMouseRotating) {
            lastMouseX = xpos;
            lastMouseY = ypos;
            return;
        }

        // calculate mouse offset
        float xoffset = (float)(lastMouseX - xpos) * mouseSensitivity;
        float yoffset = (float)(ypos - lastMouseY) * mouseSensitivity; // invert axis y
        lastMouseX = xpos;
        lastMouseY = ypos;

        // calculate the distance from camera to target
        float distance = (position - target).norm();

        Orbit(xoffset, yoffset, distance);
    }
}

void Camera::ProcessMouseButton(int button, int action, int mods) {
    // right button press/release, open/close rotate
    if (button == GLFW_MOUSE_BUTTON_RIGHT) {
        isMouseRotating = (action == GLFW_PRESS);
    }
}

void Camera::ProcessMouseScroll(double xoffset, double yoffset) {
    double xpos, ypos;
    glfwGetCursorPos(Window::GetInstance()->GetWindow(), &xpos, &ypos);
    if (xpos >0 && xpos < VIEWPORT_WIDTH && ypos > 0 && ypos < VIEWPORT_HEIGHT) {

        float scrollDelta = (float)yoffset * scrollSensitivity;
        vec3f direction = (position - target).normalized();
        float currentDistance = (position - target).norm();
        // limit min/max distance
        float newDistance = std::max(0.5f, std::min(currentDistance - scrollDelta, 50.0f));
        position = target + direction * newDistance;
        dirty = true;
    }
}


void Camera::UpdateMatrices() {
    // update look at
    viewMatrix = Transform::LookAt(position, target, up);

    // update perspective
    if (projectionType == ProjectionType::Perspective) {
        projectionMatrix = Transform::Perspective(fov, aspect, near, far);
    }
    else {
        float width = orthoSize * aspect;
        float height = orthoSize;
        projectionMatrix = Transform::Orthographic(-width / 2, width / 2, -height / 2, height / 2, near, far);
    }
}