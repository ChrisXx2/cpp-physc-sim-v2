#ifndef SURFACE_PROJECTILE_H
#define SURFACE_PROJECTILE_H
#define _USE_MATH_DEFINES
#define M_PI 3.14159265358979323846

#include "PhysicsState.h"
#include <vector>
#include <iomanip>
#include <fstream>
#include <iostream>

class SurfaceProjectileSimulator {
private:
    // Planet parameters
    double gravity;           // m/s^2
    double dragCoefficient;   // Cd (dimensionless)
    double airDensity;        // kg/m^3
    
    // Particle parameters
    double mass;              // kg
    double radius;            // m
    double crossSectionArea;  // m^2
    
    Vector2D initialPosition;
    Vector2D initialVelocity;
    
    std::vector<PhysicsState> timeline;
    
    Vector2D calculateGravityForce() const {
        return Vector2D(0, -mass * gravity);
    }
    
    Vector2D calculateDragForce(const Vector2D& velocity) const {
        double speed = velocity.magnitude();
        if (speed < 0.0001) return Vector2D(0, 0);
        
        double dragMag = 0.5 * airDensity * dragCoefficient * crossSectionArea * speed * speed;
        return velocity.normalized() * (-dragMag);
    }
    
public:
    SurfaceProjectileSimulator(
        double g, double Cd, double rho,
        double m, double r,
        Vector2D pos0, Vector2D vel0
    ) : gravity(g), dragCoefficient(Cd), airDensity(rho),
        mass(m), radius(r), 
        initialPosition(pos0), initialVelocity(vel0) {
        
        crossSectionArea = M_PI * radius * radius;
    }
    
    void simulate(double duration, double dt) {
        timeline.clear();
        
        Vector2D pos = initialPosition;
        Vector2D vel = initialVelocity;
        double cumulativeWork = 0.0;
        
        for (double t = 0; t <= duration; t += dt) {
            PhysicsState state;
            state.time = t;
            state.position = pos;
            state.velocity = vel;
            
            // Calculate forces
            state.gravityForce = calculateGravityForce();
            state.dragForce = calculateDragForce(vel);
            
            // Calculate acceleration (F = ma)
            Vector2D totalForce = state.gravityForce + state.dragForce;
            state.acceleration = totalForce / mass;
            
            // Calculate energies
            state.kineticEnergy = 0.5 * mass * vel.magnitudeSquared();
            state.potentialEnergy = mass * gravity * pos.y;
            
            // Calculate work (W = F · d)
            // Work done over this timestep
            Vector2D displacement = vel * dt;
            double deltaWork = totalForce.dot(displacement);
            cumulativeWork += deltaWork;
            state.workDone = cumulativeWork;
            
            // Fill in derived quantities
            state.calculateDerivedQuantities(initialPosition);
            
            timeline.push_back(state);
            
            // Semi-implicit Euler integration (better energy conservation)
            vel += state.acceleration * dt;
            pos += vel * dt;
            
            // Stop if particle goes underground
            if (pos.y < 0) {
                // One final state at ground level
                state.time = t + dt;
                state.position.y = 0;
                state.velocity = vel;
                state.calculateDerivedQuantities(initialPosition);
                timeline.push_back(state);
                break;
            }
        }
    }
    
    const std::vector<PhysicsState>& getTimeline() const {
        return timeline;
    }
    
    void printResults(std::ostream& out) const {
        
        out << "Initial Conditions:\n";
        out << "  Position: (" << initialPosition.x << ", " << initialPosition.y << ") m\n";
        out << "  Velocity: (" << initialVelocity.x << ", " << initialVelocity.y << ") m/s\n";
        out << "  Speed: " << initialVelocity.magnitude() << " m/s\n";
        out << "  Angle: " << initialVelocity.getAngle() * 180 / M_PI << "°\n\n";
        
        out << "Planet Parameters:\n";
        out << "  Gravity: " << gravity << " m/s²\n";
        out << "  Air Density: " << airDensity << " kg/m³\n";
        out << "  Drag Coefficient: " << dragCoefficient << "\n\n";
        
        out << "Particle Parameters:\n";
        out << "  Mass: " << mass << " kg\n";
        out << "  Radius: " << radius << " m\n";
        out << "  Cross-section: " << crossSectionArea << " m²\n\n";
        
        out << std::fixed << std::setprecision(4);
        out << "---------------------------------------------------------------------\n";
        out << "Time Data Points: " << timeline.size() << "\n";
        out << "---------------------------------------------------------------------\n\n";
    }

    void exportCSV(const std::string& filename) const {
        std::ofstream file(filename);
        
        // Header
        file << "time,pos_x,pos_y,vel_x,vel_y,speed,accel_x,accel_y,"
             << "r,theta,v_r,v_theta,a_r,a_theta,"
             << "displacement,KE,PE,total_energy,"
             << "force_x,force_y,gravity_x,gravity_y,drag_x,drag_y,work\n";
        
        // Data
        for (const auto& s : timeline) {
            file << s.time << ","
                 << s.position.x << "," << s.position.y << ","
                 << s.velocity.x << "," << s.velocity.y << ","
                 << s.speed << ","
                 << s.acceleration.x << "," << s.acceleration.y << ","
                 << s.r << "," << s.theta << ","
                 << s.v_r << "," << s.v_theta << ","
                 << s.a_r << "," << s.a_theta << ","
                 << s.displacement << ","
                 << s.kineticEnergy << "," << s.potentialEnergy << ","
                 << s.totalEnergy << ","
                 << s.totalForce.x << "," << s.totalForce.y << ","
                 << s.gravityForce.x << "," << s.gravityForce.y << ","
                 << s.dragForce.x << "," << s.dragForce.y << ","
                 << s.workDone << "\n";
        }
        
        file.close();
        std::cout << "Data exported to " << filename << "\n";
    }
};

#endif