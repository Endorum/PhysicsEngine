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

    
    

    
    
    for(int i=0;i<200;i++){
        RigidBody Circ = makeCircle({randomFloatBetween(10, 790),randomFloatBetween(10,300)}, randomFloatBetween(0, 10), 5);
        Circ.mass = randomFloatBetween(0.5, 4);
        engine.addRB(Circ);
    }
    

    RigidBody floor = makeRect({400, 550}, -PI/10, 1000, 20);
    RigidBody floor2 = makeRect({400, 550}, PI/10, 1000, 20);
    floor.freeze();
    floor2.freeze();
    engine.addRB(floor);
    engine.addRB(floor2);
    // engine.addRB(Circfloor);
    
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


        engine.calculateAll();
        
        engine.drawAll();
        
        engine.find_and_resolveCollisions();
        

        SDL_RenderPresent(renderer);

        // SDL_Delay(16); // ~60 fps
    }

    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}