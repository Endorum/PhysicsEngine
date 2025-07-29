

#include "../include/Engine.hpp"
#include "SDL_render.h"
#include "shape.hpp"
#include "vmath.hpp"
#include <array>
#include <cmath>

void Engine::resolveCollision(RigidBody* self, RigidBody* other, const CollisionInfo& info) {

    float2 ra = info.contactPoint - self->position;
    float2 rb = info.contactPoint - other->position;

    float2 va = self->velocity + perp(ra) * self->angularVelocity;
    float2 vb = other->velocity + perp(rb) * other->angularVelocity;

    float2 rv = vb - va;  // relative velocity

    float contactVel = dot(rv, info.normal);
    if (contactVel > 0) return; // separating

    float e = 0.5f;  // restitution

    float raCrossN = cross(ra, info.normal);
    float rbCrossN = cross(rb, info.normal);

    float invMassSum = 0.0f;

    if (!self->linear_fixed)  invMassSum += 1.0f / self->mass;
    if (!other->linear_fixed) invMassSum += 1.0f / other->mass;

    if (!self->angular_fixed)
        invMassSum += (raCrossN * raCrossN) / self->calculateMOI_center();

    if (!other->angular_fixed)
        invMassSum += (rbCrossN * rbCrossN) / other->calculateMOI_center();

    float j = -(1 + e) * contactVel / invMassSum;
    float2 impulse = j * info.normal;

    // Apply impulse
    if (!self->linear_fixed)
        self->velocity -= impulse / self->mass;
    if (!self->angular_fixed)
        self->angularVelocity -= raCrossN * j / self->calculateMOI_center();

    if (!other->linear_fixed)
        other->velocity += impulse / other->mass;
    if (!other->angular_fixed)
        other->angularVelocity += rbCrossN * j / other->calculateMOI_center();

    // Positional correction
    const float percent = 0.8f;
    const float slop = 0.001f;

    float correctionMag = std::max(info.penetration - slop, 0.0f) /
                          ((self->linear_fixed ? 0.0f : 1.0f / self->mass) +
                           (other->linear_fixed ? 0.0f : 1.0f / other->mass)) * percent;

    float2 correction = correctionMag * info.normal;

    if (!self->linear_fixed)
        self->position -= correction * (1.0f / self->mass);
    if (!other->linear_fixed)
        other->position += correction * (1.0f / other->mass);
}


CollisionInfo Engine::checkCircleCircle(RigidBody* a, RigidBody* b) {
    float xa = a->position.x();
    float ya = a->position.y();

    float xb = b->position.x();
    float yb = b->position.y();

    float dx = xb - xa;
    float dy = yb - ya;

    float r  = a->getAsCircle()->radius;
    r += b->getAsCircle()->radius; 

    bool collided = dx*dx + dy*dy <= r*r;
    if(collided == false) return {};

    CollisionInfo info;

    info.collided = true;
    float dist = sqrtf( dx*dx+dy*dy );

    float2 delta = b->position - a->position;

    if(dist != 0.0f){
        info.normal = delta / dist;
    }else{
        info.normal = float2{-123.0f, 456.0f}; // arbitrary normal
    }

    info.penetration = r - dist;
    
    info.contactPoint = a->position + info.normal * a->getAsCircle()->radius;

    return info;
}

CollisionInfo Engine::checkCircleRect(RigidBody* circleRB, RigidBody* rectRB) {
    Circle* circle = circleRB->getAsCircle();
    Rectangle* rect = rectRB->getAsRect();

    if (!circle || !rect) return {};

    float2 circleCenter = circleRB->position;
    float2 rectCenter   = rectRB->position;
    float  rectAngle    = rectRB->angle;

    float  hw = rect->width / 2.0f;
    float  hh = rect->height / 2.0f;

    // Step 1: Rotate circle center into rectangle's local space
    float2 rel = circleCenter - rectCenter;

    float cosA = cos(-rectAngle); // negate angle to undo rotation
    float sinA = sin(-rectAngle);

    float2 local = {
        rel.x() * cosA - rel.y() * sinA,
        rel.x() * sinA + rel.y() * cosA
    };

    // Step 2: Clamp to rectangle's bounds
    float2 clamped = {
        std::max(-hw, std::min(local.x(), hw)),
        std::max(-hh, std::min(local.y(), hh))
    };

    // Step 3: Find closest point in world space
    float2 closestWorld = {
        clamped.x() * cos(rectAngle) - clamped.y() * sin(rectAngle),
        clamped.x() * sin(rectAngle) + clamped.y() * cos(rectAngle)
    };
    closestWorld += rectCenter;

    // Step 4: Vector from closest point to circle center
    float2 diff = circleCenter - closestWorld;
    float dist2 = dot(diff, diff);
    float r     = circle->radius;

    if (dist2 > r * r) {
        return {}; // no collision
    }

    float dist = sqrt(dist2);
    float2 normal;

    if (dist > 0.0f)
        normal = diff / dist;
    else
        normal = {1.0f, 0.0f}; // arbitrary direction (circle center exactly on rectangle)

    float penetration = r - dist;

    return CollisionInfo{
        true,
        -1 * normal,
        penetration,
        closestWorld
    };
}


float2 findContactPoint(const ABCD& a, const ABCD& b, const float2& normal) {
    float minProj = std::numeric_limits<float>::max();
    float2 bestPoint;

    std::array<float2, 4> aCorners = {a.A, a.B, a.C, a.D};

    // project all of A's corners onto the normal
    for (const auto& pt : aCorners) {
        float proj = dot(pt, normal);
        if (proj < minProj) {
            minProj = proj;
            bestPoint = pt;
        }
    }

    return bestPoint;
}

CollisionInfo Engine::checkRectRect(RigidBody* a, RigidBody* b) {
    Rectangle* ra = a->getAsRect();
    Rectangle* rb = b->getAsRect();

    if (!ra || !rb) return {}; // no collision

    auto A_abcd = ra->getABCD();
    auto B_abcd = rb->getABCD();

    std::array<float2, 4> axes = {
        normalize(perp(A_abcd.B - A_abcd.A)), // edge 0 normal
        normalize(perp(A_abcd.B - A_abcd.C)), // edge 1 normal
        normalize(perp(B_abcd.B - B_abcd.A)), // edge 2 normal
        normalize(perp(B_abcd.B - B_abcd.C))  // edge 3 normal
    };

    float minOverlap = std::numeric_limits<float>::max();
    float2 collisionNormal = {0.0f, 0.0f};

    for (const auto& axis : axes) {
        float minA, maxA, minB, maxB;
        projectABCD_Onto_Axis(A_abcd, axis, minA, maxA);
        projectABCD_Onto_Axis(B_abcd, axis, minB, maxB);

        float overlap = std::min(maxA, maxB) - std::max(minA, minB);
        if (overlap <= 0.0f) {
            // Separating axis found — no collision
            return {};
        }

        // Check if this axis has the smallest overlap so far
        if (overlap < minOverlap) {
            minOverlap = overlap;
            collisionNormal = axis;
        }
    }

    // Ensure the normal points from A to B
    float2 centerA = ra->getPosition();
    float2 centerB = rb->getPosition();
    float2 direction = centerB - centerA;
    if (dot(direction, collisionNormal) < 0)
        collisionNormal = collisionNormal * (-1);

    

    return CollisionInfo{true, collisionNormal, minOverlap, findContactPoint(A_abcd, B_abcd, collisionNormal * (-1))};
}




CollisionInfo Engine::checkCollision(RigidBody* a, RigidBody* b){
    auto typeA = a->shape->getType();
    auto typeB = b->shape->getType();

    if (typeA == ShapeType::Circle && typeB == ShapeType::Circle){
        return checkCircleCircle(a,b);
    }

    if (typeA == ShapeType::Rectangle && typeB == ShapeType::Rectangle){
        return checkRectRect(a,b);
    }

    if (typeA == ShapeType::Rectangle && typeB == ShapeType::Circle){
        return checkCircleRect(b,a);
    }

    if (typeA == ShapeType::Circle && typeB == ShapeType::Rectangle){
        return checkCircleRect(a,b);
    }

    
    return {};
}