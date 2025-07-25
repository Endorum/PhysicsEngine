#include "../include/shape.hpp"
#include "SDL_render.h"
#include <SDL.h>
#include <cmath>


ABCD Rectangle::getABCD() const {
    float x = position.x();
    float y = position.y();

    float theta = angle;

    // Unrotated corners (relative to center)
    float Ax = -width/2, Ay = -height/2;
    float Bx =  width/2, By = -height/2;
    float Cx =  width/2, Cy =  height/2;
    float Dx = -width/2, Dy =  height/2;

    float cosA = cosf(theta);
    float sinA = sinf(theta);

    auto rotate = [&](float px, float py, float& outX, float& outY) {
        outX = x + px * cosA - py * sinA;
        outY = y + px * sinA + py * cosA;
    };

    float ax, ay, bx, by, cx, cy, dx, dy;

    rotate(Ax, Ay, ax, ay);
    rotate(Bx, By, bx, by);
    rotate(Cx, Cy, cx, cy);
    rotate(Dx, Dy, dx, dy);

    ABCD abcd;
    abcd.A = {ax, ay};
    abcd.B = {bx, by};
    abcd.C = {cx, cy};
    abcd.D = {dx, dy};
    return abcd;
}





void Rectangle::draw(SDL_Renderer& renderer) const {
    SDL_RenderDrawPointF(&renderer, position.x(), position.y());

    ABCD abcd = getABCD();

    
    float ax=abcd.A.x(), ay=abcd.A.y();
    float bx=abcd.B.x(), by=abcd.B.y();
    float cx=abcd.C.x(), cy=abcd.C.y();
    float dx=abcd.D.x(), dy=abcd.D.y();

    SDL_RenderDrawLineF(&renderer, ax, ay, bx, by);
    SDL_RenderDrawLineF(&renderer, bx, by, cx, cy);
    SDL_RenderDrawLineF(&renderer, cx, cy, dx, dy);
    SDL_RenderDrawLineF(&renderer, dx, dy, ax, ay);

    // drawing X

    // SDL_RenderDrawLineF(&renderer, ax, ay, cx, cy);
    // SDL_RenderDrawLineF(&renderer, bx, by, dx, dy);
}


void Circle::draw(SDL_Renderer& renderer) const {
    // draw center
    SDL_RenderDrawPointF(&renderer, position.x(), position.y());
    
    constexpr int segments = 32;
    float step = 2.0f * 3.14159265359f / segments;

    for(int i=0;i<segments;i++){
        float theta1 = i * step;
        float theta2 = (i + 1) * step;

        int x1 = static_cast<int>(position.x() + radius * cos(theta1));
        int y1 = static_cast<int>(position.y() + radius * sin(theta1));
        int x2 = static_cast<int>(position.x() + radius * cos(theta2));
        int y2 = static_cast<int>(position.y() + radius * sin(theta2));

        SDL_RenderDrawLineF(&renderer, x1, y1, x2, y2);
    }

    // draw line from center to "the right" with an angle to vizualize angles in circles
    float2 B = { position.x() + radius*cosf(angle), position.y() + radius*sinf(angle) };
    SDL_RenderDrawLineF(&renderer, position.x(), position.y(), B.x(), B.y());
}