#ifndef RB_HPP
#define RB_HPP

#include "SDL_render.h"
#include "shape.hpp"
#include "vmath.hpp"

#include <cmath>
#include <memory>
#include <utility>
// #include <string>



#define DT 0.016667

#define PI 3.1415926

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
    float angularDampening = 0.01; // /// // 

    bool moveable = true;

    std::unique_ptr<Shape> shape;

    RigidBody(std::unique_ptr<Shape> s) : shape(std::move(s)){}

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

    void freeze() { moveable = false; }

    void calculate() {
        acceleration = net_force / mass;

        velocity += acceleration * DT;
        position += velocity * DT;
        
        angle += angularVelocity * DT;

        // Dampening
        velocity *= (1.0f - liniarDamping);
        angularVelocity *= (1.0f - angularDampening);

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

    void applyForce(const float2& forceV, const float2& point){
        net_force += forceV;

        float2 r = point - position; // position = center of mass
        float toque = r.x() * forceV.y() - r.y() * forceV.x();

        float MOI = calculateMOI_center();

        if(MOI > 0.0f){
            angularVelocity += (toque / MOI) * DT;
        }
    }

    void draw(SDL_Renderer& renderer) {
        shape->setPosition(position);
        shape->setAngle(angle);

        shape->draw(renderer);
    }
};

inline RigidBody makeCircle(float2 pos, float angle, float radius) {
    auto rb = RigidBody({}); // TEMP only to create ref

    rb.position = pos;
    rb.angle = angle;

    // Now pass references to the real fields inside `rb`
    rb.shape = std::make_unique<Circle>(radius, rb.position, rb.angle);

    return rb;
}


inline RigidBody makeRect(float2 pos, float angle, float w, float h) {
    auto rb = RigidBody({}); // TEMP only to create ref

    rb.position = pos;
    rb.angle = angle;

    // Now pass references to the real fields inside `rb`
    rb.shape = std::make_unique<Rectangle>(w, h, rb.position, rb.angle);

    return rb;
}




#endif