#pragma once
#include <cmath>

namespace ra2 {

struct Vec3 { float x = 0, y = 0, z = 0; };

// Row-vector convention (as in the game's data): p' = p * M, translation in row 3. a * b applies a first, then b.
struct Mat4 {
    float m[4][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
};

inline Mat4 operator*(const Mat4& a, const Mat4& b) {
    Mat4 r;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            float s = 0;
            for (int k = 0; k < 4; ++k) s += a.m[i][k] * b.m[k][j];
            r.m[i][j] = s;
        }
    return r;
}

inline Mat4 translation(Vec3 t) {
    Mat4 r; r.m[3][0] = t.x; r.m[3][1] = t.y; r.m[3][2] = t.z; return r;
}

inline Mat4 rotationZ(float a) {
    Mat4 r; float c = std::cos(a), s = std::sin(a);
    r.m[0][0] = c; r.m[0][1] = s; r.m[1][0] = -s; r.m[1][1] = c; return r;
}

inline Mat4 rotationAxisAngle(Vec3 axis, float a) {
    float len = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
    if (len < 1e-8f) return Mat4{};
    float x = axis.x / len, y = axis.y / len, z = axis.z / len;
    float c = std::cos(a), s = std::sin(a), t = 1.0f - c;
    Mat4 r;
    r.m[0][0] = t * x * x + c;     r.m[0][1] = t * x * y + z * s; r.m[0][2] = t * x * z - y * s;
    r.m[1][0] = t * x * y - z * s; r.m[1][1] = t * y * y + c;     r.m[1][2] = t * y * z + x * s;
    r.m[2][0] = t * x * z + y * s; r.m[2][1] = t * y * z - x * s; r.m[2][2] = t * z * z + c;
    return r;
}

inline Mat4 fromQuat(float x, float y, float z, float w) {
    Mat4 r;
    r.m[0][0] = 1 - 2 * (y * y + z * z); r.m[0][1] = 2 * (x * y + z * w);     r.m[0][2] = 2 * (x * z - y * w);
    r.m[1][0] = 2 * (x * y - z * w);     r.m[1][1] = 1 - 2 * (x * x + z * z); r.m[1][2] = 2 * (y * z + x * w);
    r.m[2][0] = 2 * (x * z + y * w);     r.m[2][1] = 2 * (y * z - x * w);     r.m[2][2] = 1 - 2 * (x * x + y * y);
    return r;
}

// Inverse of an affine matrix (3x3 + translation).
inline Mat4 inverseAffine(const Mat4& a) {
    const auto& m = a.m;
    float c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    float c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    float c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    float det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    if (std::fabs(det) < 1e-12f) return Mat4{};
    float id = 1.0f / det;
    Mat4 r;
    r.m[0][0] = c00 * id;
    r.m[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * id;
    r.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * id;
    r.m[1][0] = c01 * id;
    r.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * id;
    r.m[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * id;
    r.m[2][0] = c02 * id;
    r.m[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * id;
    r.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * id;
    for (int j = 0; j < 3; ++j)
        r.m[3][j] = -(m[3][0] * r.m[0][j] + m[3][1] * r.m[1][j] + m[3][2] * r.m[2][j]);
    return r;
}

// Orthonormalizes the upper 3x3 into a unit right-handed proper rotation (det = +1)
// while preserving translation, matching D3DXQuaternionRotationMatrix + D3DXMatrixRotationQuaternion.
inline Mat4 orthonormalizeRigid(const Mat4& m) {
    auto dot = [](const float a[3], const float b[3]) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    };
    auto cross = [](const float a[3], const float b[3], float out[3]) {
        out[0] = a[1] * b[2] - a[2] * b[1];
        out[1] = a[2] * b[0] - a[0] * b[2];
        out[2] = a[0] * b[1] - a[1] * b[0];
    };
    auto norm = [&](float v[3]) {
        const float len = std::sqrt(dot(v, v));
        if (len < 1e-6f) return false;
        const float inv = 1.0f / len;
        v[0] *= inv;
        v[1] *= inv;
        v[2] *= inv;
        return true;
    };

    float r0[3] = {m.m[0][0], m.m[0][1], m.m[0][2]};
    if (!norm(r0)) { r0[0] = 1.0f; r0[1] = 0.0f; r0[2] = 0.0f; }

    float r1[3] = {m.m[1][0], m.m[1][1], m.m[1][2]};
    const float d01 = dot(r1, r0);
    r1[0] -= d01 * r0[0];
    r1[1] -= d01 * r0[1];
    r1[2] -= d01 * r0[2];
    if (!norm(r1)) {
        const float fb[3] = {0.0f, (std::fabs(r0[1]) < 0.9f) ? 1.0f : 0.0f,
                             (std::fabs(r0[1]) < 0.9f) ? 0.0f : 1.0f};
        const float df = dot(fb, r0);
        r1[0] = fb[0] - df * r0[0];
        r1[1] = fb[1] - df * r0[1];
        r1[2] = fb[2] - df * r0[2];
        norm(r1);
    }

    float r2[3];
    cross(r0, r1, r2);

    Mat4 r;
    r.m[0][0] = r0[0]; r.m[0][1] = r0[1]; r.m[0][2] = r0[2]; r.m[0][3] = 0.0f;
    r.m[1][0] = r1[0]; r.m[1][1] = r1[1]; r.m[1][2] = r1[2]; r.m[1][3] = 0.0f;
    r.m[2][0] = r2[0]; r.m[2][1] = r2[1]; r.m[2][2] = r2[2]; r.m[2][3] = 0.0f;
    r.m[3][0] = m.m[3][0]; r.m[3][1] = m.m[3][1]; r.m[3][2] = m.m[3][2]; r.m[3][3] = 1.0f;
    return r;
}

}  // namespace ra2
