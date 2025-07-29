#ifndef ENGINE_HPP
#define ENGINE_HPP

#include "RigidBody.hpp"
#include <SDL.h>

#include "shape.hpp"
#include "vmath.hpp"

#include <cstdlib>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#define g 9.81

struct CollisionInfo{
    bool collided = false;
    float2 normal = {0,0}; // collision normal -> unit vector
    float penetration = 0.0f;

    std::string str(){
        if(collided){
            return "collision info: normal: " + normal.str() + " penetration: " + std::to_string(penetration);
        }else{
            return "no collision";
        }
    }

    float2 contactPoint = {0,0};
};

class Engine{
public:
    RigidBody* addRB(std::unique_ptr<RigidBody> rb) {
        bodies.push_back(std::move(rb));
        return bodies.back().get();
    }

    Engine(SDL_Renderer& r) : renderer(r) {}

    void mouseActivation(){
        int mouseX, mouseY;
        SDL_GetMouseState(&mouseX, &mouseY);
        Uint32 buttons = SDL_GetMouseState(nullptr, nullptr);
        bool leftMouseDown = buttons & SDL_BUTTON(SDL_BUTTON_LEFT);

        for(auto& rb : bodies){
            if(leftMouseDown){
                float2 mousePos = {static_cast<float>(mouseX), static_cast<float>(mouseY)};

                float2 toMouse = mousePos - rb->position;
                float dist = mag(toMouse);

                // Avoid division by zero or exploding values
                if (dist < 1.0f) dist = 1.0f;

                
                float2 force = -500.0f * normalize(toMouse);

                rb->applyForce(force);

            }
        }
        

    }

    void applyGravity(){
        for(auto& rb : bodies) rb->applyForce({0, g});
    }

    void calculateAll(){
        const int jointIterations = ITERS;
        for (int i = 0; i < jointIterations; ++i) {
            for (auto& rb : bodies) {
                RigidBody* rb_ref = rb.get();
                enforceJointConstraints(rb_ref, &renderer);
            }
        }

        for (auto& rb : bodies) {
            rb->calculate();
        }
    }

    void resolveCollision(RigidBody* self, RigidBody* other, const CollisionInfo& info);


    void find_and_resolveCollisions() {
        const int maxIterations = 1;

        for (int i = 0; i < maxIterations; ++i) {
            auto colls = findCollisions();
            if (colls.empty()) break;

            for (auto& coll : colls) {
                RigidBody* self = std::get<0>(coll);
                RigidBody* other = std::get<1>(coll);
                const CollisionInfo& info = std::get<2>(coll);
                

                resolveCollision(self, other, info);
            }
        }
    }


    void drawAll(){
        SDL_SetRenderDrawColor(&renderer, 255, 255, 255, 255);
        for(auto& rb : bodies){
            rb->draw(renderer);
        }
    }

    CollisionInfo checkCircleCircle(RigidBody* a, RigidBody* b);
    CollisionInfo checkCircleRect(RigidBody* a, RigidBody* b);
    CollisionInfo checkRectRect(RigidBody* a, RigidBody* b);
    CollisionInfo checkCollision(RigidBody* a, RigidBody* b);

    

    std::vector<std::tuple<RigidBody*, RigidBody*, CollisionInfo>> findCollisions(){
        std::vector<std::tuple<RigidBody*, RigidBody*, CollisionInfo>> colls = {};

        for(int i=0;i<bodies.size();i++){
            for(int j=i+1;j<bodies.size();j++){
                RigidBody* a = bodies[i].get();
                RigidBody* b = bodies[j].get();

                if(!a->can_collide || !b->can_collide) continue;

                CollisionInfo info = checkCollision(a, b);
                if(info.collided){
                    colls.emplace_back(a, b, info);
                }
            }
        }


        return colls;

    }

private:
    SDL_Renderer& renderer;
    std::vector<std::unique_ptr<RigidBody>> bodies;

    
};

#endif /*ENGINE_HPP*/