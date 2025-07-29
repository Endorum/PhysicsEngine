#ifndef RB_HPP
#define RB_HPP

#include "SDL_render.h"
#include "shape.hpp"
#include "vmath.hpp"

#include <cmath>
#include <cstdlib>
#include <memory>
#include <utility>
#include <vector>
// #include <string>



#define DT 0.016667
#define ITERS 10

#define PI 3.1415926

class RigidBody;

struct Joint{
    RigidBody* connected = nullptr;
    float2 localAnchor; // relativ to this bodys center
    float2 connectedAnchor; // relativ to connected body's center
};

class RigidBody{
public: 
    float2 position;
    float2 velocity = {0,0};
    float2 acceleration = {0,0};
    float2 net_force = {0,0};

    float angle = 0.0f;
    float angularVelocity = 0; // 2 * PI;

    float mass = 1.0f;

    float liniarDamping = 0.01; // 1% slowdown per frame
    float angularDampening = 0.001; // /// // 

    bool linear_fixed = false;

    bool vertical_fix = false;
    bool horizontal_fix = false;

    bool angular_fixed = false;

    bool can_collide = true;

    bool is_motor = false;
    float fixed_rpm = 0.0f;

    std::vector<Joint> rev_joints = {};

    std::unique_ptr<Shape> shape;

    RigidBody(std::unique_ptr<Shape> s) : shape(std::move(s)){
        
    }


    void connect(RigidBody* other, float2 localAnchor, float2 connectedAnchor){
        // *joint = {other, localAnchor, connectedAnchor};
        // other->joint->connected = this;
        // other->joint->localAnchor = connectedAnchor;
        // other->joint->connectedAnchor = localAnchor;
        Joint selfjoint = {other, localAnchor, connectedAnchor};
        Joint otherjoint = {this, connectedAnchor, localAnchor};

        rev_joints.push_back(selfjoint);
        other->rev_joints.push_back(otherjoint);


    }

    Rectangle* getAsRect(){
        if(shape->getType() != ShapeType::Rectangle){
            std::cerr << "Tried to get a non Rectangle as a Rectangle" << std::endl;
            exit(1);
        }
        Rectangle* rect = dynamic_cast<Rectangle*>(shape.get());
        return rect;
    }

    Circle* getAsCircle(){
        if(shape->getType() != ShapeType::Circle){
            std::cerr << "Tried to get a non Circle as a Circle" << std::endl;
            exit(1);
        }
        Circle* circ = dynamic_cast<Circle*>(shape.get());
        return circ;
    }

    void freeze() {
        linear_fixed = true; 
        angular_fixed = true;
    }
    void pin() {
        linear_fixed = true;
    }
    void angular_fix(){
        angular_fixed = true;
    }
    void fix_vertically(){
        vertical_fix = true;
    }
    void fix_horitontally(){
        horizontal_fix = true;
    }
    void set_can_collide(bool c){
        can_collide = c;
    }
    void set_ang_vel(float v){
        angularVelocity = v;
    }
    void set_motor(float rpm){
        is_motor = true;
        fixed_rpm = rpm;
    }

    void calculate() {
        if(!linear_fixed){
            acceleration = net_force / mass;

            velocity += acceleration * DT;

            if(!vertical_fix){
                position.data[1] += velocity.data[1] * DT;
            }
            if(!horizontal_fix){
                position.data[0] += velocity.data[0] * DT;
            }
            velocity *= (1.0f - liniarDamping);
        }
        
        if(!angular_fixed){
            angle += angularVelocity * DT;
            angularVelocity *= (1.0f - angularDampening);
            angularVelocity = fixed_rpm;
        }
        

        net_force = {0.0f,0.0f};
    }

    float calculateMOI_center(){ // through center 
        switch (shape->getType()) {
            default: return -INFINITY;
            case ShapeType::Rectangle:
                {
                    Rectangle* rect = dynamic_cast<Rectangle*>(shape.get());
                    if(!rect) return -INFINITY;

                    float w = rect->width;
                    float h = rect->height;

                    return (mass / 12.0f) * (h*h + w*w);
                }
            case ShapeType::Circle: 
                {
                    Circle* circ = dynamic_cast<Circle*>(shape.get());
                    if(!circ) return -INFINITY;

                    float r = circ->radius;

                    return (mass / 2) * r * r;
                }
        }
    }
    
    void applyForce(const float2& forceV){
        applyForce(forceV, position); // applies the force at the center, no rotation should be induced
    }

    float calcMOI_about(const float2& point){
        float centerMOI = calculateMOI_center();
        
        float2 r = point - position;
        float d2 = dot(r,r);

        return centerMOI + mass * d2;
    }

    void applyForce(const float2& forceV, const float2& point){
        net_force += forceV;

        float2 r = point - position; // position = center of mass
        float toque = r.x() * forceV.y() - r.y() * forceV.x();

        float MOI = calcMOI_about(point);

        

        if(MOI > 0.0f){
            angularVelocity += (toque / MOI) * DT;
        }
    }

    float2 toWorld(float2 local){
        return position + rotate(local, angle);
    }

    

    void draw(SDL_Renderer& renderer) {
        shape->setPosition(position);
        shape->setAngle(angle);

        // draw connection points
        for(auto& rj : rev_joints){
            SDL_RenderDrawPointF(&renderer, toWorld(rj.localAnchor).x(), toWorld(rj.localAnchor).y());
        }

        shape->draw(renderer);
    }
};

inline std::unique_ptr<RigidBody> makeCircle(float2 pos, float angle, float radius) {
    auto shape = std::make_unique<Circle>(radius,pos,angle);

    auto rb = std::make_unique<RigidBody>(std::move(shape));

    rb->position = pos;
    rb->angle = angle;

    return rb;
}


inline std::unique_ptr<RigidBody> makeRect(float2 pos, float angle, float w, float h) {
    
    auto shape = std::make_unique<Rectangle>(w,h,pos,angle);

    auto rb = std::make_unique<RigidBody>(std::move(shape));

    rb->position = pos;
    rb->angle = angle;

    return rb;
}



inline void enforceJointConstraints(RigidBody* a, SDL_Renderer* renderer) {
    for (auto& joint : a->rev_joints) {
        RigidBody* b = joint.connected;
        if (!b) continue;

        float2 worldA = a->toWorld(joint.localAnchor);
        float2 worldB = b->toWorld(joint.connectedAnchor);

        float2 delta = worldB - worldA;
        float dist = mag(delta);
        if (dist < 0.001f) continue;

        float2 n = normalize(delta);
        float C = dist;

        // Calculate mass factor (simplified for now)
        float invMassA = a->linear_fixed ? 0.0f : 1.0f / a->mass;
        float invMassB = b->linear_fixed ? 0.0f : 1.0f / b->mass;

        float invMassSum = invMassA + invMassB;
        if (invMassSum == 0.0f) continue;

        // Positional correction (Baumgarte stabilization)
        float biasFactor = 0.2f; // smaller is more stable, 0.2 - 0.3 typical
        float correctionMag = (biasFactor * C) / invMassSum;
        float2 correction = correctionMag * n;

        if(!a->horizontal_fix){
            if (!a->linear_fixed)
                a->position.data[1] += correction.data[1] * invMassA;
        }
        if(!a->vertical_fix){
            if (!a->linear_fixed)
                a->position.data[0] += correction.data[0] * invMassA;
        }

        if(!b->horizontal_fix){
            if (!b->linear_fixed)
                b->position.data[1] += correction.data[1] * invMassB;
        }
        if(!b->vertical_fix){
            if (!b->linear_fixed)
                b->position.data[0] += correction.data[0] * invMassB;
        }

        // Apply position correction
        // Apply forces to generate torque (simulate pulling back to anchor point)
        float2 force = n * (C * 500.0f); // stiffness factor
        if (!a->linear_fixed || !a->angular_fixed)
            a->applyForce(force, worldA);
        if (!b->linear_fixed || !b->angular_fixed)
            b->applyForce(-1 * force, worldB);

        SDL_SetRenderDrawColor(renderer, 255, 0, 0, 255);
        SDL_RenderDrawLineF(renderer, worldA.x(), worldA.y(), worldB.x(), worldB.y());

        // std::cout << "Joint Δ: " << delta.str() << "\n";
    }
}






#endif