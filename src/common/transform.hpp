#ifndef __TRANSFORM_HPP__
#define __TRANSFORM_HPP__

#include "common.h"

namespace Transform {
    // degrees to radians
    inline float Radians(float degrees) {
        return degrees * PI / 180.0f;
    }

    // radians to degrees
    inline float Degrees(float radians) {
        return radians * 180.0f / PI;
    }

    // translate
    inline Eigen::Matrix4f Translate(const Eigen::Vector3f& translation) {
        Eigen::Matrix4f mat = Eigen::Matrix4f::Identity();
        mat.block<3, 1>(0, 3) = translation;
        return mat;
    }

    // rotate(axis x)
    inline Eigen::Matrix4f RotateX(float angle) {
        Eigen::Matrix4f mat = Eigen::Matrix4f::Identity();
        mat.block<3, 3>(0, 0) = Eigen::AngleAxisf(angle, Eigen::Vector3f::UnitX()).matrix();
        return mat;
    }

    // rotate(axis y)
    inline Eigen::Matrix4f RotateY(float angle) {
        Eigen::Matrix4f mat = Eigen::Matrix4f::Identity();
        mat.block<3, 3>(0, 0) = Eigen::AngleAxisf(angle, Eigen::Vector3f::UnitY()).matrix();
        return mat;
    }

    // rotate(axis z)
    inline Eigen::Matrix4f RotateZ(float angle) {
        Eigen::Matrix4f mat = Eigen::Matrix4f::Identity();
        mat.block<3, 3>(0, 0) = Eigen::AngleAxisf(angle, Eigen::Vector3f::UnitZ()).matrix();
        return mat;
    }

    // rotate
    inline Eigen::Matrix4f Rotate(float angle, const Eigen::Vector3f& axis) {
        Eigen::Matrix4f mat = Eigen::Matrix4f::Identity();
        mat.block<3, 3>(0, 0) = Eigen::AngleAxisf(angle, axis.normalized()).matrix();
        return mat;
    }

    // scale
    inline Eigen::Matrix4f Scale(const Eigen::Vector3f& scaling) {
        Eigen::Matrix4f mat = Eigen::Matrix4f::Identity();
        mat(0, 0) = scaling.x();
        mat(1, 1) = scaling.y();
        mat(2, 2) = scaling.z();
        return mat;
    }

    // scale
    inline Eigen::Matrix4f Scale(float scaling) {
        return Scale(Eigen::Vector3f(scaling, scaling, scaling));
    }

    // model (T, R, S)
    inline Eigen::Matrix4f Model(
        const Eigen::Vector3f& translation = Eigen::Vector3f::Zero(),
        const Eigen::Vector3f& rotation = Eigen::Vector3f::Zero(), // euler angles (radians)
        const Eigen::Vector3f& scaling = Eigen::Vector3f::Ones()) {

        Eigen::Matrix4f model = Eigen::Matrix4f::Identity();

        // scale
        model = Scale(scaling) * model;

        // rotate£¨Z->Y->X£©
        if (rotation.z() != 0.0f) model = RotateZ(rotation.z()) * model;
        if (rotation.y() != 0.0f) model = RotateY(rotation.y()) * model;
        if (rotation.x() != 0.0f) model = RotateX(rotation.x()) * model;

        // translate
        model = Translate(translation) * model;

        return model;
    }

    // view(look at)
    inline Eigen::Matrix4f LookAt(
        const Eigen::Vector3f& eye,
        const Eigen::Vector3f& center,
        const Eigen::Vector3f& up = Eigen::Vector3f::UnitY()) {

        Eigen::Vector3f f = (center - eye).normalized();
        Eigen::Vector3f u = up.normalized();
        Eigen::Vector3f s = f.cross(u).normalized();
        u = s.cross(f);

        Eigen::Matrix4f mat;
        mat << s.x(), s.y(), s.z(), -s.dot(eye),
            u.x(), u.y(), u.z(), -u.dot(eye),
            -f.x(), -f.y(), -f.z(), f.dot(eye),
            0, 0, 0, 1;

        return mat;
    }

    // orthographic
    inline Eigen::Matrix4f Orthographic(
        float left, float right,
        float bottom, float top,
        float near, float far) {

        Eigen::Matrix4f mat = Eigen::Matrix4f::Zero();

        mat(0, 0) = 2.0f / (right - left);
        mat(1, 1) = 2.0f / (top - bottom);
        mat(2, 2) = -2.0f / (far - near);
        mat(3, 3) = 1.0f;

        mat(0, 3) = -(right + left) / (right - left);
        mat(1, 3) = -(top + bottom) / (top - bottom);
        mat(2, 3) = -(far + near) / (far - near);

        return mat;
    }

    // perspective
    inline Eigen::Matrix4f Perspective(
        float fovY,    // vertical field of view (radians)
        float aspect,  // aspect ratio£¨width/height£©
        float near,    // near plane
        float far) {   // far plane

        Eigen::Matrix4f mat = Eigen::Matrix4f::Zero();

        float tanHalfFov = std::tan(fovY / 2.0f);

        mat(0, 0) = 1.0f / (aspect * tanHalfFov);
        mat(1, 1) = 1.0f / tanHalfFov;
        mat(2, 2) = -(far + near) / (far - near);
        mat(2, 3) = -(2.0f * far * near) / (far - near);
        mat(3, 2) = -1.0f;

        return mat;
    }

    // perspective fov
    inline Eigen::Matrix4f PerspectiveFov(
        float fovX,    // horizontal field of view (radians)
        float fovY,    // vertical field of view (radians)
        float near,    // near plane
        float far) {   // far plane

        Eigen::Matrix4f mat = Eigen::Matrix4f::Zero();

        float tanHalfFovX = std::tan(fovX / 2.0f);
        float tanHalfFovY = std::tan(fovY / 2.0f);

        mat(0, 0) = 1.0f / tanHalfFovX;
        mat(1, 1) = 1.0f / tanHalfFovY;
        mat(2, 2) = -(far + near) / (far - near);
        mat(2, 3) = -(2.0f * far * near) / (far - near);
        mat(3, 2) = -1.0f;

        return mat;
    }

    // MVP
    inline Eigen::Matrix4f MVP(
        const Eigen::Matrix4f& model,
        const Eigen::Matrix4f& view,
        const Eigen::Matrix4f& projection) {

        return projection * view * model;
    }

    // MV
    inline Eigen::Matrix4f ModelView(
        const Eigen::Matrix4f& model,
        const Eigen::Matrix4f& view) {

        return view * model;
    }

    // quaternion to matrix
    inline Eigen::Matrix4f QuaternionToMatrix(const Eigen::Quaternionf& quat) {
        Eigen::Matrix4f mat = Eigen::Matrix4f::Identity();
        mat.block<3, 3>(0, 0) = quat.toRotationMatrix();
        return mat;
    }

    // decompose transform matrix
    inline void DecomposeMatrix(
        const Eigen::Matrix4f& transform,
        Eigen::Vector3f& translation,
        Eigen::Quaternionf& rotation,
        Eigen::Vector3f& scaling) {

        // translate
        translation = transform.block<3, 1>(0, 3);

        // rotate to quaternion
        Eigen::Matrix3f rotMat = transform.block<3, 3>(0, 0);
        rotation = Eigen::Quaternionf(rotMat);

        // scale
        scaling.x() = rotMat.row(0).norm();
        scaling.y() = rotMat.row(1).norm();
        scaling.z() = rotMat.row(2).norm();
    }

}

#endif