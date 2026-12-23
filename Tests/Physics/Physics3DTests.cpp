#include "YourWorld/Physics/PhysicsWorld3D.hpp"
#include "YourWorld/World/World3D.hpp"

#include <cmath>
#include <iostream>

int main() {
    using namespace yw;

    PhysicsWorld3D physics;
    if (!physics.initialize(8192, 1)) {
        std::cerr << "PhysicsWorld3D initialization failed.\n";
        return 1;
    }

    World3D world;

    Transform3D floorTransform;
    floorTransform.position = {0.0f, -0.5f, 0.0f};
    floorTransform.scale = {22.0f, 1.0f, 22.0f};
    GameObject3D& floor = world.createObject("Ground", 0, floorTransform);
    // Match the runtime ground: local half-extents are scaled by the transform.
    floor.collider = Collider3D::makeBox({0.5f, 0.5f, 0.5f});
    floor.body.isStatic = true;
    floor.body.mass = 0.0f;
    floor.body.friction = 0.92f;
    if (!physics.createBody(floor)) {
        std::cerr << "Could not create ground body.\n";
        return 1;
    }

    Transform3D sphereTransform;
    sphereTransform.position = {0.0f, 3.0f, 0.0f};
    GameObject3D& sphere = world.createObject("Falling Sphere", 0, sphereTransform);
    sphere.collider = Collider3D::makeSphere(0.5f);
    sphere.body.mass = 1.0f;
    sphere.body.friction = 0.65f;
    sphere.body.restitution = 0.05f;
    const ObjectId3D sphereId = sphere.id;
    if (!physics.createBody(sphere)) {
        std::cerr << "Could not create falling sphere.\n";
        return 1;
    }

    // Mirror the engine's first 64-body granular prototype.
    constexpr int countX = 4;
    constexpr int countY = 4;
    constexpr int countZ = 4;
    constexpr float radius = 0.105f;
    constexpr float spacing = 0.205f;
    for (int layer = 0; layer < countY; ++layer) {
        for (int z = 0; z < countZ; ++z) {
            for (int x = 0; x < countX; ++x) {
                const float stagger = (layer % 2 == 0) ? 0.0f : spacing * 0.5f;
                Transform3D grainTransform;
                grainTransform.position = {
                    -0.34f + static_cast<float>(x) * spacing + stagger,
                    0.50f + static_cast<float>(layer) * spacing,
                    2.45f + static_cast<float>(z) * spacing
                };
                grainTransform.scale = {radius / 0.5f, radius / 0.5f, radius / 0.5f};
                GameObject3D& grain = world.createObject("Sand Grain", 0, grainTransform);
                grain.collider = Collider3D::makeSphere(0.5f);
                grain.body.mass = 0.025f;
                grain.body.friction = 0.62f;
                grain.body.restitution = 0.16f;
                if (!physics.createBody(grain)) {
                    std::cerr << "Could not create granular test body.\n";
                    physics.shutdown();
                    return 1;
                }
            }
        }
    }

    if (physics.bodyCount() != 66) {
        std::cerr << "Unexpected Jolt body count: " << physics.bodyCount() << "\n";
        physics.shutdown();
        return 1;
    }

    for (int step = 0; step < 240; ++step) {
        physics.step(world, 1.0f / 60.0f, 1);
    }

    const GameObject3D* settledSphere = world.find(sphereId);
    if (settledSphere == nullptr) {
        std::cerr << "Falling sphere disappeared from the world.\\n";
        physics.shutdown();
        return 1;
    }
    const float settledY = settledSphere->transform.position.y;
    if (!std::isfinite(settledY) || settledY < 0.35f || settledY > 0.65f) {
        std::cerr << "3D sphere did not settle on the floor. y=" << settledY << '\n';
        physics.shutdown();
        return 1;
    }

    if (std::abs(settledSphere->body.linearVelocity.y) > 0.75f) {
        std::cerr << "3D sphere retained excessive vertical velocity. vy="
                  << settledSphere->body.linearVelocity.y << '\n';
        physics.shutdown();
        return 1;
    }

    physics.shutdown();
    std::cout << "Jolt 3D 66-body stress, gravity, contact and synchronization passed.\n";
    return 0;
}
