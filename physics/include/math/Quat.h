#ifndef QUAT_H
#define QUAT_H

#include "Vec3.h"
#include <cmath>

struct Quat {
    float w, x, y, z;

    Quat() : w(1), x(0), y(0), z(0) {} // identity
    Quat(float _w, float _x, float _y, float _z) : w(_w), x(_x), y(_y), z(_z) {}

    // From axis-angle (angle in radians)
    static Quat fromAxisAngle(const Vec3& axis, float angle) {
        float halfAngle = angle * 0.5f;
        float s = std::sin(halfAngle);
        return Quat(std::cos(halfAngle), axis.x * s, axis.y * s, axis.z * s);
    }

    // Multiply (Hamilton product)
    Quat operator*(const Quat& q) const {
        return Quat(
            w * q.w - x * q.x - y * q.y - z * q.z,
            w * q.x + x * q.w + y * q.z - z * q.y,
            w * q.y - x * q.z + y * q.w + z * q.x,
            w * q.z + x * q.y - y * q.x + z * q.w
        );
    }

    // Add scaled quaternion (for integration)
    Quat& operator+=(const Quat& q) {
        w += q.w; x += q.x; y += q.y; z += q.z;
        return *this;
    }

    Quat operator*(float s) const {
        return Quat(w * s, x * s, y * s, z * s);
    }

    // Conjugate
    Quat conjugate() const {
        return Quat(w, -x, -y, -z);
    }

    // Normalize
    void normalize() {
        float len = std::sqrt(w*w + x*x + y*y + z*z);
        if (len > 0.0001f) {
            w /= len; x /= len; y /= len; z /= len;
        }
    }

    // Rotate a vector by this quaternion
    Vec3 rotate(const Vec3& v) const {
        Quat qv(0, v.x, v.y, v.z);
        Quat result = (*this) * qv * this->conjugate();
        return Vec3(result.x, result.y, result.z);
    }

    // Convert to 3x3 rotation matrix (column-major for OpenGL/Raylib)
    void toMatrix(float* matrix) const {
        // matrix must be 16 floats (4x4, but we fill upper-left 3x3, rest identity)
        float xx = x*x, yy = y*y, zz = z*z;
        float xy = x*y, xz = x*z, yz = y*z;
        float wx = w*x, wy = w*y, wz = w*z;

        // First column
        matrix[0] = 1.0f - 2.0f * (yy + zz);
        matrix[1] = 2.0f * (xy + wz);
        matrix[2] = 2.0f * (xz - wy);
        matrix[3] = 0.0f;

        // Second column
        matrix[4] = 2.0f * (xy - wz);
        matrix[5] = 1.0f - 2.0f * (xx + zz);
        matrix[6] = 2.0f * (yz + wx);
        matrix[7] = 0.0f;

        // Third column
        matrix[8]  = 2.0f * (xz + wy);
        matrix[9]  = 2.0f * (yz - wx);
        matrix[10] = 1.0f - 2.0f * (xx + yy);
        matrix[11] = 0.0f;

        // Fourth column
        matrix[12] = 0.0f;
        matrix[13] = 0.0f;
        matrix[14] = 0.0f;
        matrix[15] = 1.0f;
    }
};

#endif