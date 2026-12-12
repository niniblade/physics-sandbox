#include "raylib.h"
#include "raymath.h"
#include "math/Vec3.h"
#include "math/Quat.h"
#include "physics/RigidBody.h"
#include "physics/Collision.h"
#include "physics/SpatialHashGrid.h"
#include "physics/Fluid.h"          // <-- your new SPH code
#include <vector>
#include <cmath>
#include <algorithm>
#include <random>

// Convert Vec3 to raylib's Vector3
inline Vector3 ToRaylib(const Vec3& v) { return (Vector3){ v.x, v.y, v.z }; }

// --- Draw a filled oriented box ---
void DrawOrientedBoxSolid(const Vec3& position, const Vec3& halfExtents, const Quat& orientation, Color color) {
    Vec3 c[8] = {
        Vec3(-halfExtents.x, -halfExtents.y, -halfExtents.z),
        Vec3( halfExtents.x, -halfExtents.y, -halfExtents.z),
        Vec3( halfExtents.x,  halfExtents.y, -halfExtents.z),
        Vec3(-halfExtents.x,  halfExtents.y, -halfExtents.z),
        Vec3(-halfExtents.x, -halfExtents.y,  halfExtents.z),
        Vec3( halfExtents.x, -halfExtents.y,  halfExtents.z),
        Vec3( halfExtents.x,  halfExtents.y,  halfExtents.z),
        Vec3(-halfExtents.x,  halfExtents.y,  halfExtents.z)
    };
    for (int i = 0; i < 8; i++) c[i] = position + orientation.rotate(c[i]);

    int faces[6][4] = {
        {0,1,2,3}, // bottom
        {4,5,6,7}, // top
        {0,1,5,4}, // front
        {2,3,7,6}, // back
        {0,3,7,4}, // left
        {1,2,6,5}  // right
    };
    for (int f = 0; f < 6; f++) {
        DrawTriangle3D(ToRaylib(c[faces[f][0]]), ToRaylib(c[faces[f][1]]), ToRaylib(c[faces[f][2]]), color);
        DrawTriangle3D(ToRaylib(c[faces[f][0]]), ToRaylib(c[faces[f][2]]), ToRaylib(c[faces[f][3]]), color);
    }
}

// --- Draw oriented box wireframe ---
void DrawOrientedBoxWire(const Vec3& position, const Vec3& halfExtents, const Quat& orientation, Color color) {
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
    for (int i = 0; i < 8; i++) corners[i] = position + orientation.rotate(corners[i]);

    int edges[12][2] = {
        {0,1}, {1,2}, {2,3}, {3,0},
        {4,5}, {5,6}, {6,7}, {7,4},
        {0,4}, {1,5}, {2,6}, {3,7}
    };
    for (auto& e : edges) DrawLine3D(ToRaylib(corners[e[0]]), ToRaylib(corners[e[1]]), color);
}

// --- Ray-sphere intersection ---
bool RaycastSphere(const Ray& ray, const RigidBody& body, float& t, Vec3& hitPoint) {
    Vec3 ro(ray.position.x, ray.position.y, ray.position.z);
    Vec3 rd(ray.direction.x, ray.direction.y, ray.direction.z);
    Vec3 ocVec = body.position - ro;
    float proj = ocVec.dot(rd);
    if (proj < 0.0f) return false;
    Vec3 closestPoint = ro + rd * proj;
    float distSq = (body.position - closestPoint).lengthSquared();
    if (distSq > body.radius * body.radius) return false;
    float offset = std::sqrt(body.radius * body.radius - distSq);
    t = proj - offset;
    hitPoint = ro + rd * t;
    return true;
}

// --- Ray-box intersection (bounding sphere) ---
bool RaycastBox(const Ray& ray, const RigidBody& body, float& t, Vec3& hitPoint) {
    float r = body.halfExtents.length();
    Vec3 ro(ray.position.x, ray.position.y, ray.position.z);
    Vec3 rd(ray.direction.x, ray.direction.y, ray.direction.z);
    Vec3 ocVec = body.position - ro;
    float proj = ocVec.dot(rd);
    if (proj < 0.0f) return false;
    Vec3 closestPoint = ro + rd * proj;
    float distSq = (body.position - closestPoint).lengthSquared();
    if (distSq > r * r) return false;
    float offset = std::sqrt(r * r - distSq);
    t = proj - offset;
    hitPoint = ro + rd * t;
    return true;
}

// --- Spawn a random sphere or box at/around spawnCenter ---
RigidBody MakeRandomBody(std::mt19937& rng, const Vec3& spawnCenter) {
    std::uniform_real_distribution<float> shapeDist(0.0f, 1.0f);
    std::uniform_real_distribution<float> horizontalJitter(-2.5f, 2.5f);
    std::uniform_real_distribution<float> heightJitter(0.0f, 2.5f);
    std::uniform_real_distribution<float> sizeDist(0.35f, 0.9f);
    std::uniform_real_distribution<float> restitutionDist(0.2f, 0.8f);
    std::uniform_real_distribution<float> angVelDist(-1.5f, 1.5f);

    RigidBody body;
    body.position = spawnCenter + Vec3(horizontalJitter(rng), heightJitter(rng), horizontalJitter(rng));

    if (shapeDist(rng) < 0.5f) {
        body.shapeType = ShapeType::SPHERE;
        body.radius = sizeDist(rng) * 0.6f;
        body.restitution = restitutionDist(rng);
        body.setMass(1.0f + body.radius * 2.0f);
    } else {
        body.shapeType = ShapeType::BOX;
        body.halfExtents = Vec3(sizeDist(rng), sizeDist(rng), sizeDist(rng));
        body.restitution = restitutionDist(rng) * 0.6f;
        body.angularVelocity = Vec3(angVelDist(rng), angVelDist(rng), angVelDist(rng));
        float volume = body.halfExtents.x * body.halfExtents.y * body.halfExtents.z * 8.0f;
        body.setMass(1.0f + volume);
    }
    return body;
}

// --- Mouse joint ---
void ApplyMouseJoint(RigidBody& body, const Vec3& target, float stiffness, float damping) {
    Vec3 displacement = target - body.position;
    Vec3 springForce = displacement * stiffness;
    Vec3 dampingForce = body.velocity * (-damping);
    body.applyForce(springForce + dampingForce);
}

// ======================================================================
int main() {
    const int screenWidth = 1280;
    const int screenHeight = 720;
    InitWindow(screenWidth, screenHeight, "3D Physics Sandbox + Fluid");
    SetTargetFPS(60);

    Camera3D camera = { 0 };
    camera.position = (Vector3){ 10.0f, 8.0f, 10.0f };
    camera.target = (Vector3){ 0.0f, 2.0f, 0.0f };
    camera.up = (Vector3){ 0.0f, 1.0f, 0.0f };
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    std::vector<RigidBody> bodies;

    // ---- Initial rigid bodies ----
    RigidBody sphere;
    sphere.position = Vec3(0.0f, 8.0f, 0.0f);
    sphere.shapeType = ShapeType::SPHERE;
    sphere.radius = 0.5f;
    sphere.restitution = 0.7f;
    sphere.setMass(1.0f);
    bodies.push_back(sphere);

    RigidBody sphere2;
    sphere2.position = Vec3(1.5f, 10.0f, 2.0f);
    sphere2.shapeType = ShapeType::SPHERE;
    sphere2.radius = 0.5f;
    sphere2.restitution = 0.7f;
    sphere2.setMass(1.0f);
    bodies.push_back(sphere2);

    RigidBody box1;
    box1.position = Vec3(2.0f, 10.0f, 0.0f);
    box1.shapeType = ShapeType::BOX;
    box1.halfExtents = Vec3(0.8f, 0.8f, 0.8f);
    box1.restitution = 0.3f;
    box1.angularVelocity = Vec3(0.5f, 0.2f, 0.3f);
    box1.setMass(1.5f);
    bodies.push_back(box1);

    RigidBody box2;
    box2.position = Vec3(-2.5f, 12.0f, 1.5f);
    box2.shapeType = ShapeType::BOX;
    box2.halfExtents = Vec3(1.2f, 0.6f, 1.2f);
    box2.restitution = 0.4f;
    box2.angularVelocity = Vec3(1.0f, 0.0f, 0.5f);
    box2.setMass(3.0f);
    bodies.push_back(box2);

    const Vec3 gravity(0.0f, -9.81f, 0.0f);
    const float floorY = 0.0f;

    // ---- Spawning ----
    std::random_device rd;
    std::mt19937 spawnRng(rd());
    const Vec3 spawnPoint(0.0f, 9.0f, 0.0f);
    const size_t maxBodies = 200;

    // ---- Broad-phase spatial hash grid ----
    SpatialHashGrid broadphaseGrid(2.0f);
    std::vector<std::pair<int, int>> candidatePairs;

    int draggedBodyIndex = -1;
    Vec3 dragTarget;
    float mouseSpringStiffness = 50.0f;
    float mouseSpringDamping = 10.0f;

    // ---- Orbit camera state ----
    Vec3 camTarget(0.0f, 2.0f, 0.0f);
    float camDistance = 14.0f;
    float camYaw   = 0.7854f;
    float camPitch = 0.5f;
    const float camSensitivity = 0.005f;
    const float camZoomSpeed   = 1.0f;
    const float camMinDist     = 3.0f;
    const float camMaxDist     = 50.0f;
    const float camMinPitch    = -1.4f;
    const float camMaxPitch    =  1.4f;

    // ======= FLUID SETUP =======
    FluidWorld fluid;
    fluid.bounds.min = Vec3(-5.0f, floorY, -5.0f);
    fluid.bounds.max = Vec3( 5.0f, 20.0f, 5.0f);
    // initial pool of water
    fluid.addBlock(Vec3(-3.0f, floorY + 0.5f, -3.0f), 10, 5, 10, 0.15f);
    // ===========================

    while (!WindowShouldClose()) {
        float dt = GetFrameTime();
        if (dt > 0.1f) dt = 0.1f;

        // ---- Camera controls (right-click orbit, scroll zoom) ----
        if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
            Vector2 delta = GetMouseDelta();
            camYaw   -= delta.x * camSensitivity;
            camPitch += delta.y * camSensitivity;
            camPitch  = std::clamp(camPitch, camMinPitch, camMaxPitch);
        }
        float wheel = GetMouseWheelMove();
        if (wheel != 0.0f) {
            camDistance -= wheel * camZoomSpeed;
            camDistance  = std::clamp(camDistance, camMinDist, camMaxDist);
        }
        camera.position.x = camTarget.x + camDistance * std::cos(camPitch) * std::sin(camYaw);
        camera.position.y = camTarget.y + camDistance * std::sin(camPitch);
        camera.position.z = camTarget.z + camDistance * std::cos(camPitch) * std::cos(camYaw);
        camera.target = (Vector3){ camTarget.x, camTarget.y, camTarget.z };

        // ---- Spawning rigid bodies ----
        if (IsKeyPressed(KEY_SPACE) && bodies.size() < maxBodies) {
            bodies.push_back(MakeRandomBody(spawnRng, spawnPoint));
        }
        if (IsKeyPressed(KEY_R)) {
            bodies.clear();
            draggedBodyIndex = -1;

            RigidBody s1;
            s1.position = Vec3(0.0f, 8.0f, 0.0f);
            s1.shapeType = ShapeType::SPHERE;
            s1.radius = 0.5f;
            s1.restitution = 0.7f;
            s1.setMass(1.0f);
            bodies.push_back(s1);

            RigidBody s2;
            s2.position = Vec3(1.5f, 10.0f, 2.0f);
            s2.shapeType = ShapeType::SPHERE;
            s2.radius = 0.5f;
            s2.restitution = 0.7f;
            s2.setMass(1.0f);
            bodies.push_back(s2);

            RigidBody b1;
            b1.position = Vec3(2.0f, 10.0f, 0.0f);
            b1.shapeType = ShapeType::BOX;
            b1.halfExtents = Vec3(0.8f, 0.8f, 0.8f);
            b1.restitution = 0.3f;
            b1.angularVelocity = Vec3(0.5f, 0.2f, 0.3f);
            b1.setMass(1.5f);
            bodies.push_back(b1);

            RigidBody b2;
            b2.position = Vec3(-2.5f, 12.0f, 1.5f);
            b2.shapeType = ShapeType::BOX;
            b2.halfExtents = Vec3(1.2f, 0.6f, 1.2f);
            b2.restitution = 0.4f;
            b2.angularVelocity = Vec3(1.0f, 0.0f, 0.5f);
            b2.setMass(3.0f);
            bodies.push_back(b2);

            fluid.clear();
            fluid.addBlock(Vec3(-3.0f, floorY + 0.5f, -3.0f), 10, 5, 10, 0.15f);
        }

        // ---- Spawn fluid block ----
        if (IsKeyPressed(KEY_F)) {
            // Spawn a 5x5x5 block at camera target + (0,3,0) so it falls into view
            Vec3 pos(camTarget.x, camTarget.y + 3.0f, camTarget.z);
            fluid.addBlock(pos, 5, 5, 5, 0.12f);
        }

        // ---- Mouse picking (rigid bodies) ----
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            Ray ray = GetMouseRay(GetMousePosition(), camera);
            float closestT = INFINITY;
            int hitIndex = -1;
            Vec3 hitPoint;
            for (int i = 0; i < (int)bodies.size(); i++) {
                float t;
                Vec3 hp;
                bool hit = false;
                if (bodies[i].shapeType == ShapeType::SPHERE)
                    hit = RaycastSphere(ray, bodies[i], t, hp);
                else
                    hit = RaycastBox(ray, bodies[i], t, hp);
                if (hit && t < closestT) {
                    closestT = t;
                    hitIndex = i;
                    hitPoint = hp;
                }
            }
            if (hitIndex != -1) {
                draggedBodyIndex = hitIndex;
                bodies[draggedBodyIndex].isDragging = true;
                dragTarget = hitPoint;
            }
        }

        if (IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
            if (draggedBodyIndex != -1) {
                bodies[draggedBodyIndex].isDragging = false;
                draggedBodyIndex = -1;
            }
        }

        if (draggedBodyIndex != -1) {
            Ray ray = GetMouseRay(GetMousePosition(), camera);
            Vector3 camForward = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
            Vec3 planeNormal(camForward.x, camForward.y, camForward.z);
            Vec3 planePoint = bodies[draggedBodyIndex].position;
            Vec3 ro(ray.position.x, ray.position.y, ray.position.z);
            Vec3 rd(ray.direction.x, ray.direction.y, ray.direction.z);
            float denom = rd.dot(planeNormal);
            if (std::abs(denom) > 0.0001f) {
                float t = (planePoint - ro).dot(planeNormal) / denom;
                if (t > 0.0f) dragTarget = ro + rd * t;
            }
        }

        // ---- Physics update (rigid bodies) ----
        const float restitutionThreshold = 0.5f;
        const float frictionCoeff = 0.3f;

        // 1. Forces & integration
        for (auto& body : bodies) {
            body.applyForce(gravity * body.mass);
            if (body.isDragging && &body == &bodies[draggedBodyIndex]) {
                ApplyMouseJoint(body, dragTarget, mouseSpringStiffness, mouseSpringDamping);
            }
            body.integrate(dt);
        }

        // 2. Floor collisions
        std::vector<std::vector<ContactPoint>> floorContacts(bodies.size());
        for (size_t i = 0; i < bodies.size(); i++) {
            floorContacts[i] = (bodies[i].shapeType == ShapeType::SPHERE)
                ? SphereFloorContacts(bodies[i], floorY)
                : BoxFloorContacts(bodies[i], floorY);
            ResolveFloorContacts(bodies[i], floorContacts[i], restitutionThreshold, frictionCoeff);
        }

        // 3. Inter-body collisions
        float maxExtent = 0.0f;
        for (const auto& body : bodies) {
            float extent = (body.shapeType == ShapeType::SPHERE)
                ? body.radius
                : body.halfExtents.length();
            maxExtent = std::max(maxExtent, extent);
        }
        broadphaseGrid.setCellSize(std::max(maxExtent * 2.0f, 1.0f));
        broadphaseGrid.build(bodies);
        broadphaseGrid.computeCandidatePairs(candidatePairs);

        std::vector<ContactManifold> interManifolds;
        for (auto& pair : candidatePairs) {
            RigidBody& a = bodies[pair.first];
            RigidBody& b = bodies[pair.second];
            ContactManifold m;
            if (a.shapeType == ShapeType::SPHERE && b.shapeType == ShapeType::SPHERE)
                m = SphereSphereContacts(a, b);
            else if (a.shapeType == ShapeType::SPHERE && b.shapeType == ShapeType::BOX)
                m = SphereBoxContacts(a, b);
            else if (a.shapeType == ShapeType::BOX && b.shapeType == ShapeType::SPHERE)
                m = SphereBoxContacts(b, a);
            else if (a.shapeType == ShapeType::BOX && b.shapeType == ShapeType::BOX)
                m = BoxBoxContacts(a, b);
            if (!m.points.empty())
                interManifolds.push_back(m);
        }
        ResolveInterBodyContacts(interManifolds, restitutionThreshold, frictionCoeff);

        // 4. Sleep / damping for bodies on floor
        for (size_t i = 0; i < bodies.size(); i++) {
            if (!floorContacts[i].empty()) {
                bodies[i].velocity *= 0.98f;
                bodies[i].angularVelocity *= 0.98f;
                if (bodies[i].velocity.length() < 0.05f && bodies[i].angularVelocity.length() < 0.05f) {
                    bodies[i].velocity = Vec3(0,0,0);
                    bodies[i].angularVelocity = Vec3(0,0,0);
                }
            }
        }

        // ======= FLUID SIMULATION (sub-stepped for stability) =======
        const int fluidSubsteps = 4;
        float fluidDt = dt / fluidSubsteps;
        for (int step = 0; step < fluidSubsteps; ++step) {
            fluid.step(fluidDt, gravity, bodies);
        }
        // ============================================================

        // ---- Rendering ----
        BeginDrawing();
        ClearBackground(RAYWHITE);
        BeginMode3D(camera);
        DrawGrid(20, 1.0f);
        DrawPlane((Vector3){0, floorY, 0}, (Vector2){20,20}, Fade(BLUE, 0.2f));

        // Draw fluid particles
        for (const auto& p : fluid.particles) {
            DrawSphere(ToRaylib(p.position), 0.04f, SKYBLUE);
        }

        // Draw fluid bounds (wireframe)
        Vector3 bmin = ToRaylib(fluid.bounds.min);
        Vector3 bmax = ToRaylib(fluid.bounds.max);
        DrawCubeWiresV((Vector3){
            (bmin.x + bmax.x) * 0.5f,
            (bmin.y + bmax.y) * 0.5f,
            (bmin.z + bmax.z) * 0.5f
        }, (Vector3){bmax.x - bmin.x, bmax.y - bmin.y, bmax.z - bmin.z}, DARKGRAY);

        // Draw rigid bodies
        for (const auto& body : bodies) {
            if (body.shapeType == ShapeType::SPHERE) {
                DrawSphere(ToRaylib(body.position), body.radius, RED);
                DrawSphereWires(ToRaylib(body.position), body.radius, 8, 8, MAROON);
            } else {
                DrawOrientedBoxSolid(body.position, body.halfExtents, body.orientation, BLUE);
                DrawOrientedBoxWire(body.position, body.halfExtents, body.orientation, DARKBLUE);
            }
        }

        if (draggedBodyIndex != -1) {
            DrawSphere(ToRaylib(dragTarget), 0.1f, GREEN);
            DrawLine3D(ToRaylib(bodies[draggedBodyIndex].position), ToRaylib(dragTarget), DARKGREEN);
        }

        EndMode3D();
        DrawFPS(10, 10);
        DrawText(TextFormat("Bodies: %d | Particles: %d", (int)bodies.size(), (int)fluid.particles.size()), 10, 35, 20, DARKGRAY);
        DrawText("Left: drag | Right: orbit | Scroll: zoom | Space: spawn body | R: reset | F: add water", 10, screenHeight - 30, 20, DARKGRAY);
        EndDrawing();
    }

    CloseWindow();
    return 0;
}