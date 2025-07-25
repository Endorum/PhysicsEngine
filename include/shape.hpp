#pragma once
#include "SDL_render.h"
#include "vmath.hpp"
#include <iostream>

enum class ShapeType{
None,
    Circle,
    Rectangle
};

class Shape{
protected:
    float2 position;
    float angle;


public:
    Shape(float2& pos, float& angle) : position(pos), angle(angle){}
    virtual ~Shape() = default;

    virtual ShapeType getType() const = 0;

    virtual void draw(SDL_Renderer& renderer) const = 0;


    void setPosition(float2& pos) { position = pos; }
    void setAngle(float a) { angle = a; }


    const float2& getPosition() const { return position; }
    float getAngle() const { return angle; }
};

class Circle : public Shape{
public:
    float radius;

    Circle(float r, float2& pos, float& ang) : Shape(pos, ang), radius(r) {}

    ShapeType getType() const override { return ShapeType::Circle; }

    void draw(SDL_Renderer& renderer) const override;
};

struct ABCD{
    float2 A,B,C,D;
};

class Rectangle : public Shape{
public:
    float width;
    float height;

    Rectangle(float w, float h, float2& pos, float& ang) : Shape(pos, ang), width(w), height(h){}

    ShapeType getType() const override { return ShapeType::Rectangle; }

    
    ABCD getABCD() const;
    

    void draw(SDL_Renderer& renderer) const override;
};

inline void projectABCD_Onto_Axis(const ABCD& abcd, const float2& axis, float& min, float& max){
    min = max = dot(abcd.A, axis);
    std::array<float2, 4> corners = {abcd.A, abcd.B, abcd.C, abcd.D};
    for(int i=1;i<4;i++){
        float proj = dot(corners[i], axis);
        min = std::min(min, proj);
        max = std::max(max, proj);
    }
}

inline bool isSeperatingAxis(const ABCD& a, const ABCD& b, const float2& axis){
    float minA, maxA, minB, maxB;

    projectABCD_Onto_Axis(a, axis, minA, maxA);
    projectABCD_Onto_Axis(b, axis, minB, maxB);

    return maxA < minB || maxB < minA;
}