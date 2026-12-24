#include "YourWorld/Math/Mat4.hpp"
#include "YourWorld/Renderer/Mesh3D.hpp"
#include "YourWorld/World/Transform3D.hpp"
#include "YourWorld/World/World3D.hpp"

#include <cmath>
#include <iostream>

namespace {
[[nodiscard]] bool near(float lhs, float rhs, float epsilon = 1.0e-4f) {
    return std::abs(lhs - rhs) <= epsilon;
}
}

int main() {
    using namespace yw;

    const Vec3 xAxis{1.0f, 0.0f, 0.0f};
    const Vec3 yAxis{0.0f, 1.0f, 0.0f};
    const Vec3 zAxis = cross(xAxis, yAxis);
    if (!near(zAxis.x, 0.0f) || !near(zAxis.y, 0.0f) || !near(zAxis.z, 1.0f)) {
        std::cerr << "Vec3 cross product test failed.\n";
        return 1;
    }

    const Mat4 identity = Mat4::identity();
    const Mat4 translated = Mat4::translation({3.0f, -2.0f, 5.0f});
    const Mat4 product = identity * translated;
    if (!near(product.at(0, 3), 3.0f) ||
        !near(product.at(1, 3), -2.0f) ||
        !near(product.at(2, 3), 5.0f)) {
        std::cerr << "Mat4 multiplication/translation test failed.\n";
        return 1;
    }

    const Mat4 view = Mat4::lookAt(
        {0.0f, 0.0f, 5.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f});
    if (!near(view.at(2, 3), -5.0f)) {
        std::cerr << "Look-at camera test failed.\n";
        return 1;
    }

    constexpr float nearPlane = 0.05f;
    constexpr float farPlane = 500.0f;
    const Mat4 projection = Mat4::perspective(
        1.04719755f, 16.0f / 9.0f, nearPlane, farPlane);
    const float nearDepth = (
        projection.at(2, 2) * -nearPlane + projection.at(2, 3)) / nearPlane;
    const float farDepth = (
        projection.at(2, 2) * -farPlane + projection.at(2, 3)) / farPlane;
    if (!near(nearDepth, 0.0f) || !near(farDepth, 1.0f) ||
        !near(projection.at(3, 2), -1.0f) || !near(projection.at(1, 1), projection.at(0, 0) * (16.0f / 9.0f))) {
        std::cerr << "Vulkan 0..1 perspective projection test failed.\n";
        return 1;
    }

    const Mat4 orthographic = Mat4::orthographic(
        -640.0f, 640.0f, -360.0f, 360.0f, nearPlane, farPlane);
    const float orthographicNearDepth =
        orthographic.at(2, 2) * -nearPlane + orthographic.at(2, 3);
    const float orthographicFarDepth =
        orthographic.at(2, 2) * -farPlane + orthographic.at(2, 3);
    if (!near(orthographicNearDepth, 0.0f) ||
        !near(orthographicFarDepth, 1.0f) ||
        !near(orthographic.at(0, 0) * 640.0f + orthographic.at(0, 3), 1.0f) ||
        !near(orthographic.at(1, 1) * 360.0f + orthographic.at(1, 3), 1.0f)) {
        std::cerr << "Orthographic Vulkan 0..1 projection test failed.\n";
        return 1;
    }

    Transform3D transform;
    transform.position = {2.0f, 4.0f, 6.0f};
    transform.scale = {2.0f, 3.0f, 4.0f};
    const Mat4 model = transform.matrix();
    if (!near(model.at(0, 3), 2.0f) ||
        !near(model.at(1, 3), 4.0f) ||
        !near(model.at(2, 3), 6.0f) ||
        !near(model.at(0, 0), 2.0f) ||
        !near(model.at(1, 1), 3.0f) ||
        !near(model.at(2, 2), 4.0f)) {
        std::cerr << "Transform3D matrix test failed.\n";
        return 1;
    }

    const renderer::Mesh3D cube = renderer::Mesh3D::makeCube();
    const renderer::Mesh3D plane = renderer::Mesh3D::makePlane();
    const renderer::Mesh3D sphere = renderer::Mesh3D::makeUvSphere(16, 8);
    if (!cube.isValid() || cube.vertices.size() != 24 || cube.indices.size() != 36 ||
        !plane.isValid() || plane.vertices.size() != 4 || plane.indices.size() != 6 ||
        !sphere.isValid() || sphere.vertices.size() != 153 || sphere.indices.size() != 768) {
        std::cerr << "Primitive mesh generation test failed.\n";
        return 1;
    }

    World3D world;
    const auto& object = world.createObject("Test Cube", 1, transform);
    if (world.size() != 1 || object.id == 0 || world.find(object.id) == nullptr) {
        std::cerr << "World3D object creation test failed.\n";
        return 1;
    }

    std::cout << "3D math, Vulkan camera projection, transforms, meshes and World3D tests passed.\n";
    return 0;
}
