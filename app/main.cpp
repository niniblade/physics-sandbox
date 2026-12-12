#include "raylib.h"
#include "raymath.h"

#include "math/Vec3.h"
#include "math/Quat.h"
#include "physics/Collision.h"
#include "physics/Simulation.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

namespace {

constexpr int SCREEN_WIDTH = 1280;
constexpr int SCREEN_HEIGHT = 720;
constexpr float FIXED_DT = 1.0f / 120.0f;
constexpr int MAX_STEPS_PER_FRAME = 8;

Vector3 ToRaylib(const Vec3& v) { return (Vector3){ v.x, v.y, v.z }; }
Vec3 Vector3ToVec3(const Vector3& v) { return Vec3(v.x, v.y, v.z); }

// raylib 6 renamed GetMouseRay to GetScreenToWorldRay.
Ray MouseWorldRay(Vector2 position, const Camera3D& camera) {
#if defined(RAYLIB_VERSION_MAJOR) && RAYLIB_VERSION_MAJOR >= 6
    return GetScreenToWorldRay(position, camera);
#else
    return GetMouseRay(position, camera);
#endif
}

Vec3 LerpVec(const Vec3& a, const Vec3& b, float t) {
    return a + (b - a) * t;
}

Quat LerpQuat(const Quat& a, const Quat& bRaw, float t) {
    float dot = a.w * bRaw.w + a.x * bRaw.x + a.y * bRaw.y + a.z * bRaw.z;
    Quat b = (dot < 0.0f) ? Quat(-bRaw.w, -bRaw.x, -bRaw.y, -bRaw.z) : bRaw;
    Quat result(a.w + (b.w - a.w) * t,
                a.x + (b.x - a.x) * t,
                a.y + (b.y - a.y) * t,
                a.z + (b.z - a.z) * t);
    result.normalize();
    return result;
}

void DrawOrientedBoxSolid(const Vec3& position, const Vec3& halfExtents,
                          const Quat& orientation, Color color) {
    Vec3 corners[8] = {
        Vec3(-halfExtents.x, -halfExtents.y, -halfExtents.z),
        Vec3( halfExtents.x, -halfExtents.y, -halfExtents.z),
        Vec3( halfExtents.x,  halfExtents.y, -halfExtents.z),
        Vec3(-halfExtents.x,  halfExtents.y, -halfExtents.z),
        Vec3(-halfExtents.x, -halfExtents.y,  halfExtents.z),
        Vec3( halfExtents.x, -halfExtents.y,  halfExtents.z),
        Vec3( halfExtents.x,  halfExtents.y,  halfExtents.z),
        Vec3(-halfExtents.x,  halfExtents.y,  halfExtents.z)
    };
    for (int i = 0; i < 8; ++i) corners[i] = position + orientation.rotate(corners[i]);

    const int faces[6][4] = {
        {0, 1, 2, 3}, {4, 5, 6, 7}, {0, 1, 5, 4},
        {2, 3, 7, 6}, {0, 3, 7, 4}, {1, 2, 6, 5}
    };
    for (const auto& face : faces) {
        DrawTriangle3D(ToRaylib(corners[face[0]]), ToRaylib(corners[face[1]]),
                       ToRaylib(corners[face[2]]), color);
        DrawTriangle3D(ToRaylib(corners[face[0]]), ToRaylib(corners[face[2]]),
                       ToRaylib(corners[face[3]]), color);
    }
}

void DrawOrientedBoxWire(const Vec3& position, const Vec3& halfExtents,
                         const Quat& orientation, Color color) {
    Vec3 corners[8] = {
        Vec3(-halfExtents.x, -halfExtents.y, -halfExtents.z),
        Vec3( halfExtents.x, -halfExtents.y, -halfExtents.z),
        Vec3( halfExtents.x,  halfExtents.y, -halfExtents.z),
        Vec3(-halfExtents.x,  halfExtents.y, -halfExtents.z),
        Vec3(-halfExtents.x, -halfExtents.y,  halfExtents.z),
        Vec3( halfExtents.x, -halfExtents.y,  halfExtents.z),
        Vec3( halfExtents.x,  halfExtents.y,  halfExtents.z),
        Vec3(-halfExtents.x,  halfExtents.y,  halfExtents.z)
    };
    for (int i = 0; i < 8; ++i) corners[i] = position + orientation.rotate(corners[i]);

    const int edges[12][2] = {
        {0,1}, {1,2}, {2,3}, {3,0}, {4,5}, {5,6},
        {6,7}, {7,4}, {0,4}, {1,5}, {2,6}, {3,7}
    };
    for (const auto& edge : edges)
        DrawLine3D(ToRaylib(corners[edge[0]]), ToRaylib(corners[edge[1]]), color);
}

Scene ParseScene(const std::string& name) {
    if (name == "stack") return Scene::Stack;
    if (name == "dam-break" || name == "dam_break") return Scene::DamBreak;
    return Scene::Default;
}

void PrintUsage() {
    std::printf("Usage: sandbox [--scene default|stack|dam-break] [--capture FILE] [--capture-frame N] [--help]\n");
    std::printf("  default    four bodies and a shallow water pool\n");
    std::printf("  stack      eight-box stacking tower\n");
    std::printf("  dam-break  collapsing fluid column with one box\n");
    std::printf("  capture    save a PNG of frame N and exit (for README assets)\n");
}

} // namespace

int main(int argc, char** argv) {
    Scene scene = Scene::Default;
    std::string capturePath;
    int captureFrame = 240;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            PrintUsage();
            return 0;
        } else if (arg == "--scene" && i + 1 < argc) {
            scene = ParseScene(argv[++i]);
        } else if (arg.rfind("--scene=", 0) == 0) {
            scene = ParseScene(arg.substr(8));
        } else if (arg == "--capture" && i + 1 < argc) {
            capturePath = argv[++i];
        } else if (arg == "--capture-frame" && i + 1 < argc) {
            captureFrame = std::max(0, std::atoi(argv[++i]));
        }
    }

    InitWindow(SCREEN_WIDTH, SCREEN_HEIGHT, "3D Physics Sandbox + Fluid");
    SetTargetFPS(60);
    HideCursor();

    Camera3D camera = { 0 };
    camera.position = (Vector3){ 10.0f, 8.0f, 10.0f };
    camera.target = (Vector3){ 0.0f, 2.0f, 0.0f };
    camera.up = (Vector3){ 0.0f, 1.0f, 0.0f };
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    SimulationWorld world(scene);
    std::mt19937 spawnRng(std::random_device{}());

    Vec3 camTarget(0.0f, 2.0f, 0.0f);
    float camDistance = 14.0f;
    float camYaw = 0.7854f;
    float camPitch = 0.5f;
    constexpr float CAM_SENSITIVITY = 0.005f;
    constexpr float CAM_ZOOM_SPEED = 1.0f;
    constexpr float CAM_MIN_DIST = 3.0f;
    constexpr float CAM_MAX_DIST = 50.0f;
    constexpr float CAM_MIN_PITCH = -1.4f;
    constexpr float CAM_MAX_PITCH = 1.4f;

    Vec3 dragTarget;
    float accumulator = 0.0f;
    int frameNumber = 0;

    while (!WindowShouldClose()) {
        float frameDt = GetFrameTime();
        if (frameDt > 0.1f) frameDt = 0.1f;

        if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
            Vector2 delta = GetMouseDelta();
            camYaw -= delta.x * CAM_SENSITIVITY;
            camPitch = std::clamp(camPitch + delta.y * CAM_SENSITIVITY,
                                  CAM_MIN_PITCH, CAM_MAX_PITCH);
        }
        float wheel = GetMouseWheelMove();
        if (wheel != 0.0f)
            camDistance = std::clamp(camDistance - wheel * CAM_ZOOM_SPEED,
                                     CAM_MIN_DIST, CAM_MAX_DIST);

        camera.position.x = camTarget.x + camDistance * std::cos(camPitch) * std::sin(camYaw);
        camera.position.y = camTarget.y + camDistance * std::sin(camPitch);
        camera.position.z = camTarget.z + camDistance * std::cos(camPitch) * std::cos(camYaw);
        camera.target = (Vector3){ camTarget.x, camTarget.y, camTarget.z };

        if (IsKeyPressed(KEY_SPACE)) world.spawnRandom(spawnRng);
        if (IsKeyPressed(KEY_R)) { world.reset(); accumulator = 0.0f; }
        if (IsKeyPressed(KEY_F))
            world.addFluidBlock(Vec3(camTarget.x, camTarget.y + 3.0f, camTarget.z), 5, 0.12f);
        if (IsKeyPressed(KEY_J)) world.addJointBetweenClosest();
        if (IsKeyPressed(KEY_K)) world.clearJoints();

        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            Ray ray = MouseWorldRay(GetMousePosition(), camera);
            RayQuery query{(Vector3ToVec3(ray.position)), Vector3ToVec3(ray.direction)};
            float closestT = INFINITY;
            int hitIndex = -1;
            Vec3 hitPoint;
            for (int i = 0; i < static_cast<int>(world.bodies.size()); ++i) {
                float t;
                Vec3 point;
                const RigidBody& body = world.bodies[i];
                bool hit = (body.shapeType == ShapeType::SPHERE)
                    ? RaycastSphere(query, body, t, point)
                    : RaycastOBB(query, body, t, point);
                if (hit && t < closestT) {
                    closestT = t;
                    hitIndex = i;
                    hitPoint = point;
                }
            }
            if (hitIndex >= 0) world.setDrag(hitIndex, hitPoint);
        }

        if (IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) world.clearDrag();

        const int dragIndex = world.dragIndex();
        if (dragIndex >= 0 && dragIndex < static_cast<int>(world.bodies.size())) {
            Ray ray = MouseWorldRay(GetMousePosition(), camera);
            Vector3 cameraForward = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
            Vec3 planeNormal(cameraForward.x, cameraForward.y, cameraForward.z);
            Vec3 planePoint = world.bodies[dragIndex].position;
            Vec3 origin = Vector3ToVec3(ray.position);
            Vec3 direction = Vector3ToVec3(ray.direction);
            float denominator = direction.dot(planeNormal);
            if (std::fabs(denominator) > 0.0001f) {
                float t = (planePoint - origin).dot(planeNormal) / denominator;
                if (t > 0.0f) dragTarget = origin + direction * t;
            }
            world.setDrag(dragIndex, dragTarget);
        }

        accumulator += frameDt;
        int steps = 0;
        while (accumulator >= FIXED_DT && steps < MAX_STEPS_PER_FRAME) {
            world.step(FIXED_DT);
            accumulator -= FIXED_DT;
            ++steps;
        }
        if (steps == MAX_STEPS_PER_FRAME) accumulator = 0.0f;
        const float alpha = accumulator / FIXED_DT;

        BeginDrawing();
        ClearBackground(RAYWHITE);
        BeginMode3D(camera);
        DrawGrid(20, 1.0f);
        DrawPlane((Vector3){ 0, 0, 0 }, (Vector2){ 20, 20 }, Fade(BLUE, 0.2f));

        for (size_t i = 0; i < world.fluid.particles.size(); ++i) {
            Vec3 p = world.fluid.particles[i].position;
            if (i < world.previousParticlePositions.size())
                p = LerpVec(world.previousParticlePositions[i], p, alpha);
            DrawSphere(ToRaylib(p), 0.04f, SKYBLUE);
        }

        Vector3 boundsMin = ToRaylib(world.fluid.bounds.min);
        Vector3 boundsMax = ToRaylib(world.fluid.bounds.max);
        DrawCubeWiresV((Vector3){(boundsMin.x + boundsMax.x) * 0.5f,
                                 (boundsMin.y + boundsMax.y) * 0.5f,
                                 (boundsMin.z + boundsMax.z) * 0.5f},
                       (Vector3){boundsMax.x - boundsMin.x,
                                 boundsMax.y - boundsMin.y,
                                 boundsMax.z - boundsMin.z}, DARKGRAY);

        for (size_t i = 0; i < world.bodies.size(); ++i) {
            const RigidBody& body = world.bodies[i];
            Vec3 position = body.position;
            Quat orientation = body.orientation;
            if (i < world.previousPositions.size()) {
                position = LerpVec(world.previousPositions[i], position, alpha);
                orientation = LerpQuat(world.previousOrientations[i], orientation, alpha);
            }
            if (body.shapeType == ShapeType::SPHERE) {
                DrawSphere(ToRaylib(position), body.radius, RED);
                DrawSphereWires(ToRaylib(position), body.radius, 8, 8, MAROON);
            } else {
                DrawOrientedBoxSolid(position, body.halfExtents, orientation, BLUE);
                DrawOrientedBoxWire(position, body.halfExtents, orientation, DARKBLUE);
            }
        }

        for (const auto& joint : world.joints.joints()) {
            const int a = joint.bodyA();
            const int b = joint.bodyB();
            if (a < 0 || b < 0 || a >= static_cast<int>(world.bodies.size()) ||
                b >= static_cast<int>(world.bodies.size())) continue;
            DrawLine3D(ToRaylib(world.bodies[a].position),
                       ToRaylib(world.bodies[b].position), YELLOW);
        }

        if (dragIndex >= 0 && dragIndex < static_cast<int>(world.bodies.size())) {
            DrawSphere(ToRaylib(dragTarget), 0.1f, GREEN);
            DrawLine3D(ToRaylib(world.bodies[dragIndex].position),
                       ToRaylib(dragTarget), DARKGREEN);
        }
        EndMode3D();

        DrawFPS(10, 10);
        DrawText(TextFormat("Bodies: %d | Particles: %d | Joints: %d",
                            static_cast<int>(world.bodies.size()),
                            static_cast<int>(world.fluid.particles.size()),
                            static_cast<int>(world.joints.size())), 10, 35, 20, DARKGRAY);
        DrawText("Left: drag | Right: orbit | Scroll: zoom | Space: spawn | R: reset | F: water | J: joint | K: clear joints",
                 10, SCREEN_HEIGHT - 30, 20, DARKGRAY);
        EndDrawing();

        if (!capturePath.empty() && frameNumber >= captureFrame) {
            TakeScreenshot(capturePath.c_str());
            std::printf("Captured frame %d to %s\n", frameNumber, capturePath.c_str());
            break;
        }
        ++frameNumber;
    }

    CloseWindow();
    return 0;
}
