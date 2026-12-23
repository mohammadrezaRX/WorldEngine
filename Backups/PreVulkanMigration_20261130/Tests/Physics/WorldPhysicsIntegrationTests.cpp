#include "YourWorld/Physics/PhysicsWorld2D.hpp"
#include "YourWorld/World/World2D.hpp"

#include <cmath>
#include <iostream>

namespace {

bool near(float value, float target, float tolerance) {
    return std::isfinite(value) && std::abs(value - target) <= tolerance;
}

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

} // namespace

int main() {
    using namespace yw;

    PhysicsWorld2D::Settings settings{};
    settings.gravity = {0.0f, 980.0f};
    settings.pixelsPerMeter = 100.0f;
    settings.subStepCount = 8;

    PhysicsWorld2D physics(settings);
    World2D world;

    (void)world.createBox("Ground", {500.0f, 500.0f}, {1000.0f, 40.0f},
        0.0f, renderer::Color{80, 90, 105, 255}, true);

    const ObjectId circleId = world.createCircle(
        "Circle", {180.0f, 60.0f}, 20.0f, 1.0f,
        renderer::Color{70, 180, 235, 255}).id;

    const ObjectId lowerId = world.createBox(
        "Stack Lower", {380.0f, 460.0f}, {40.0f, 40.0f}, 1.0f,
        renderer::Color{180, 140, 220, 255}).id;
    const ObjectId middleId = world.createBox(
        "Stack Middle", {380.0f, 420.0f}, {40.0f, 40.0f}, 1.0f,
        renderer::Color{180, 140, 220, 255}).id;
    const ObjectId upperId = world.createBox(
        "Stack Upper", {380.0f, 380.0f}, {40.0f, 40.0f}, 1.0f,
        renderer::Color{180, 140, 220, 255}).id;

    constexpr float dt = 1.0f / 120.0f;
    for (int i = 0; i < 1200; ++i) physics.step(world, dt);

    const GameObject2D* circle = world.find(circleId);
    const GameObject2D* lower = world.find(lowerId);
    const GameObject2D* middle = world.find(middleId);
    const GameObject2D* upper = world.find(upperId);

    if (!circle || !lower || !middle || !upper) return fail("object lookup after simulation");

    // Floor top is y=480. Circle radius is 20 pixels.
    if (!near(circle->transform.position.y, 460.0f, 3.0f)) {
        std::cerr << "Circle Y: " << circle->transform.position.y << '\n';
        return fail("circle-floor contact");
    }

    if (!near(lower->transform.position.y, 460.0f, 3.0f) ||
        !near(middle->transform.position.y, 420.0f, 4.0f) ||
        !near(upper->transform.position.y, 380.0f, 5.0f)) {
        std::cerr << "Stack Y: " << lower->transform.position.y << ", "
                  << middle->transform.position.y << ", "
                  << upper->transform.position.y << '\n';
        return fail("three-box stack stability");
    }

    const ObjectId temporaryId = world.createCircle(
        "Temporary", {700.0f, 80.0f}, 12.0f, 0.5f,
        renderer::Color{220, 120, 90, 255}).id;

    // A freshly spawned object may be grabbed before its first physics registration.
    if (!physics.setObjectKinematic(temporaryId, true))
        return fail("queue drag for newly created object");
    physics.step(world, dt);
    const GameObject2D* firstHeld = world.find(temporaryId);
    if (!firstHeld || !near(firstHeld->transform.position.y, 80.0f, 0.1f))
        return fail("newly created object registers as held");
    if (!physics.setObjectKinematic(temporaryId, false))
        return fail("release newly registered object");
    physics.step(world, dt);

    const std::size_t beforeEdit = physics.bodyCount();

    if (beforeEdit != 6U) return fail("new object body registration");

    if (!physics.setObjectTransform(temporaryId, {720.0f, 130.0f}, 0.25f))
        return fail("runtime object transform");
    if (!physics.setObjectVelocity(temporaryId, {35.0f, 0.0f}, 0.4f))
        return fail("runtime velocity editing");
    GameObject2D* temporary = world.find(temporaryId);
    if (!temporary) return fail("temporary object lookup before property edit");
    temporary->body.friction = 0.25f;
    temporary->body.restitution = 0.70f;
    if (!physics.setObjectMaterial(temporaryId,
        temporary->body.friction, temporary->body.restitution))
        return fail("runtime material editing");
    if (!physics.setObjectMass(temporaryId, 1.75f))
        return fail("runtime mass editing");

    physics.step(world, dt);

    const GameObject2D* edited = world.find(temporaryId);
    if (!edited) return fail("edited object still exists");
    if (!near(edited->transform.rotation, 0.25f, 0.02f))
        return fail("physics rotation synchronized to GameObject");
    if (!near(edited->body.mass, 1.75f, 0.05f))
        return fail("runtime mass synchronized to GameObject");
    if (!near(edited->body.friction, 0.25f, 0.001f) ||
        !near(edited->body.restitution, 0.70f, 0.001f))
        return fail("material values retained by GameObject");

    if (!physics.setObjectKinematic(temporaryId, true))
        return fail("begin kinematic editor drag");
    if (!physics.setObjectTransform(temporaryId, {740.0f, 160.0f}, 0.25f))
        return fail("move object while held");
    for (int i = 0; i < 120; ++i) physics.step(world, dt);

    const GameObject2D* held = world.find(temporaryId);
    if (!held || !near(held->transform.position.x, 740.0f, 0.5f) ||
        !near(held->transform.position.y, 160.0f, 0.5f))
        return fail("held object remains attached without gravity");
    if (!near(held->body.mass, 1.75f, 0.05f))
        return fail("held object retains its dynamic mass");

    if (!physics.setObjectKinematic(temporaryId, false))
        return fail("release object back to dynamic mode");
    physics.step(world, dt);
    const GameObject2D* released = world.find(temporaryId);
    if (!released || released->body.velocity.y <= 0.0f)
        return fail("released object returns to gravity simulation");
    if (!near(released->body.mass, 1.75f, 0.05f))
        return fail("released object restores its dynamic mass");

    if (!physics.removeObject(temporaryId))
        return fail("explicit native body removal");
    if (!world.destroy(temporaryId))
        return fail("GameObject deletion");
    if (physics.bodyCount() != beforeEdit - 1U)
        return fail("native body count after deletion");

    std::cout << "PASS: GameObject-to-Box2D synchronization\n"
              << "PASS: circle uses a true circle collider and rests on floor\n"
              << "PASS: three-box stack remains stable\n"
              << "PASS: runtime transform and velocity editing\n"
              << "PASS: runtime mass, friction and restitution editing\n"
              << "PASS: newly spawned objects can be grabbed before first physics registration\n"
              << "PASS: held objects remain attached and retain mass\n"
              << "PASS: released objects restore mass and dynamic gravity simulation\n"
              << "PASS: GameObject deletion removes native physics body\n"
              << "Bodies remaining: " << physics.bodyCount() << '\n';
    return 0;
}
