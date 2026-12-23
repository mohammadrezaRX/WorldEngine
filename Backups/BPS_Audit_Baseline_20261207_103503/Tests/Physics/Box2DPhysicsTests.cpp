#include "YourWorld/Physics/Box2DWorld2D.hpp"

#include <cmath>
#include <iostream>

using namespace yw::physics;

namespace {

bool nearOrAbove(float value, float minimum) {
    return std::isfinite(value) && value >= minimum;
}

} // namespace

int main() {
    Box2DWorld2D::Settings settings{};
    settings.gravity = {0.0f, -9.81f};
    settings.subStepCount = 6;
    Box2DWorld2D world(settings);

    BodyDefinition2D floorDef{};
    floorDef.type = BodyType2D::Static;
    floorDef.position = {0.0f, -0.5f};
    const BodyId2D floor = world.createBox(floorDef, {20.0f, 0.5f}, Material2D{0.0f, 0.9f, 0.0f});
    if (!floor) {
        std::cerr << "FAIL: floor creation\n";
        return 1;
    }

    BodyDefinition2D ballDef{};
    ballDef.type = BodyType2D::Dynamic;
    ballDef.position = {-5.0f, 5.0f};
    ballDef.bullet = true;
    const BodyId2D ball = world.createCircle(ballDef, 0.5f, Material2D{1.0f, 0.55f, 0.2f});
    if (!ball) {
        std::cerr << "FAIL: circle creation\n";
        return 1;
    }

    BodyDefinition2D boxDef{};
    boxDef.type = BodyType2D::Dynamic;
    boxDef.position = {0.0f, 5.0f};
    const BodyId2D box = world.createBox(boxDef, {0.5f, 0.5f}, Material2D{1.0f, 0.65f, 0.05f});
    if (!box) {
        std::cerr << "FAIL: box creation\n";
        return 1;
    }

    BodyDefinition2D lowerDef{};
    lowerDef.type = BodyType2D::Dynamic;
    lowerDef.position = {4.0f, 0.55f};
    const BodyId2D lower = world.createBox(lowerDef, {0.5f, 0.5f});
    BodyDefinition2D middleDef = lowerDef;
    middleDef.position.y = 1.62f;
    const BodyId2D middle = world.createBox(middleDef, {0.5f, 0.5f});
    BodyDefinition2D upperDef = lowerDef;
    upperDef.position.y = 2.69f;
    const BodyId2D upper = world.createBox(upperDef, {0.5f, 0.5f});
    if (!lower || !middle || !upper) {
        std::cerr << "FAIL: stack creation\n";
        return 1;
    }

    constexpr float dt = 1.0f / 60.0f;
    for (int i = 0; i < 900; ++i) {
        world.step(dt);
    }

    BodyState2D ballState{};
    BodyState2D boxState{};
    BodyState2D lowerState{};
    BodyState2D middleState{};
    BodyState2D upperState{};

    if (!world.getBodyState(ball, ballState) ||
        !world.getBodyState(box, boxState) ||
        !world.getBodyState(lower, lowerState) ||
        !world.getBodyState(middle, middleState) ||
        !world.getBodyState(upper, upperState)) {
        std::cerr << "FAIL: body state query\n";
        return 1;
    }

    // These are regression guardrails, not a claim that numerical overlap is identically zero.
    if (!nearOrAbove(ballState.position.y, 0.40f)) {
        std::cerr << "FAIL: circle penetrated the floor; y=" << ballState.position.y << '\n';
        return 1;
    }
    if (!nearOrAbove(boxState.position.y, 0.40f)) {
        std::cerr << "FAIL: box penetrated the floor; y=" << boxState.position.y << '\n';
        return 1;
    }
    if (!nearOrAbove(lowerState.position.y, 0.40f) ||
        !nearOrAbove(middleState.position.y, 1.30f) ||
        !nearOrAbove(upperState.position.y, 2.20f)) {
        std::cerr << "FAIL: stacked boxes are not resting at plausible heights\n"
                  << "lower=" << lowerState.position.y
                  << " middle=" << middleState.position.y
                  << " upper=" << upperState.position.y << '\n';
        return 1;
    }

    std::cout << "PASS: circle-floor contact\n"
              << "PASS: box-floor contact\n"
              << "PASS: three-box stack stability\n"
              << "PASS: body state queries\n"
              << "Bodies checked: " << world.bodyCount() << '\n';
    return 0;
}