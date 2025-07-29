#include <cmath>
#include <random>
#include <string>
#include <memory>

#include <SDL.h>

#include "../include/RigidBody.hpp"
#include "../include/Engine.hpp"
#include "../include/vmath.hpp"
#include "SDL_events.h"
#include "SDL_mouse.h"
#include "SDL_render.h"
#include "SDL_timer.h"

constexpr int WINDOW_WIDTH = 800;
constexpr int WINDOW_HEIGHT = 600;


float randomFloatBetween(float min, float max){
    static std::random_device rd;
    static std::mt19937 gen(rd());

    std::uniform_int_distribution<> dist(min, max);
    return dist(gen);
}

int main(){

    // Init SDL
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        std::cerr << "SDL could not initialize! SDL_Error: " << SDL_GetError() << "\n";
        return 1;
    }

    SDL_Window* window = SDL_CreateWindow("Physics Engine",
                                          SDL_WINDOWPOS_CENTERED,
                                          SDL_WINDOWPOS_CENTERED,
                                          WINDOW_WIDTH, WINDOW_HEIGHT,
                                          SDL_WINDOW_SHOWN);

    if (!window) {
        std::cerr << "Window could not be created! SDL_Error: " << SDL_GetError() << "\n";
        SDL_Quit();
        return 1;
    }

    SDL_Renderer* renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);
    if (!renderer) {
        std::cerr << "Renderer could not be created! SDL_Error: " << SDL_GetError() << "\n";
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    // init SDL done
    
    
    // init simulation
    Engine engine(*renderer);

    
    

    
    
    // for(int i=0;i<200;i++){
    //     RigidBody Circ = makeCircle({randomFloatBetween(10, 790),randomFloatBetween(10,300)}, randomFloatBetween(0, 10), 5);
    //     Circ.mass = randomFloatBetween(0.5, 4);
    //     engine.addRB(Circ);
    // }
    


    
    
    auto floor = makeRect({200,300}, 0, 400, 40);
    floor->freeze();
    engine.addRB(std::move(floor));


    auto slider = makeRect({250,260}, 0, 200, 40);
    slider->angular_fix();
    slider->fix_vertically();
    slider->set_can_collide(false);
    slider->mass = 10.0f;
    auto slider_ref = engine.addRB(std::move(slider));

    auto arm = makeRect({460, 260}, 00, 300, 20);
    arm->set_can_collide(false);
    arm->mass = 10.0f;
    auto arm_ref = engine.addRB(std::move(arm));

    auto wheel = makeCircle({620, 260}, 0, 40);
    wheel->set_can_collide(false);
    wheel->pin();
    wheel->set_motor(2*PI);
    wheel->mass = 10.0f;
    auto wheel_ref = engine.addRB(std::move(wheel));

    // slider -> arm
    slider_ref->connect(arm_ref, {90,0}, {-140,0});

    // arm -> wheel
    arm_ref->connect(wheel_ref, {140, 0}, {-35, 0});

    
    

    
    // simulation loop
    bool running = true;
    SDL_Event event;
    
    while(running){
        while(SDL_PollEvent(&event)){
            if(event.type == SDL_QUIT) running = false;
        }
        
        SDL_SetRenderDrawColor(renderer, 30, 30, 30, 255);
        SDL_RenderClear(renderer);

        engine.mouseActivation();

    
        engine.applyGravity();
        engine.find_and_resolveCollisions();
        engine.calculateAll();
    
        engine.drawAll();

        SDL_RenderPresent(renderer);

        SDL_Delay(1/DT); // ~60 fps
    }

    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}