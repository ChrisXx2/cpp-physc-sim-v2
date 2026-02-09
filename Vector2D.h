// ============================================================================
// Vector2D.h - 2D Vector Math
// ============================================================================
#ifndef VECTOR2D_H
#define VECTOR2D_H

#include <cmath>
#include <iostream>

struct Vector2D {
    double x, y;
    
    Vector2D() : x(0), y(0) {}
    Vector2D(double x, double y) : x(x), y(y) {}
    
    Vector2D operator+(const Vector2D& v) const { return {x + v.x, y + v.y}; }
    Vector2D operator-(const Vector2D& v) const { return {x - v.x, y - v.y}; }
    Vector2D operator*(double s) const { return {x * s, y * s}; }
    Vector2D operator/(double s) const { return {x / s, y / s}; }
    Vector2D& operator+=(const Vector2D& v) { x += v.x; y += v.y; return *this; }
    
    double magnitude() const { return std::sqrt(x*x + y*y); }
    double magnitudeSquared() const { return x*x + y*y; }
    Vector2D normalized() const { 
        double m = magnitude(); 
        return (m > 0) ? (*this / m) : Vector2D(0, 0); 
    }
    
    // Polar coordinates
    double getAngle() const { return std::atan2(y, x); }  // radians
    
    static Vector2D fromPolar(double r, double theta) {
        return {r * std::cos(theta), r * std::sin(theta)};
    }
    
    double dot(const Vector2D& v) const { return x * v.x + y * v.y; }
};

#endif