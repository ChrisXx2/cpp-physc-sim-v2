// ============================================================================
// PhysicsState.h - Snapshot of particle state at time t
// ============================================================================
#ifndef PHYSICS_STATE_H
#define PHYSICS_STATE_H

#include "Vector2D.h"

struct PhysicsState {
    double time;
    
    // Cartesian coordinates
    Vector2D position;
    Vector2D velocity;
    Vector2D acceleration;
    
    // Polar coordinates (relative to origin)
    double r;           // radial distance
    double theta;       // angle (radians)
    double v_r;         // radial velocity
    double v_theta;     // tangential velocity
    double a_r;         // radial acceleration
    double a_theta;     // tangential acceleration
    
    // Scalar quantities
    double speed;
    double displacement;  // from initial position
    
    // Energy
    double kineticEnergy;
    double potentialEnergy;
    double totalEnergy;
    
    // Forces
    Vector2D totalForce;
    Vector2D gravityForce;
    Vector2D dragForce;
    
    // Work
    double workDone;  // cumulative work done by all forces
    
    void calculateDerivedQuantities(const Vector2D& initialPos) {
        // Speed
        speed = velocity.magnitude();
        
        // Displacement from initial position
        displacement = (position - initialPos).magnitude();
        
        // Polar coordinates
        r = position.magnitude();
        theta = position.getAngle();
        
        // Polar velocities
        if (r > 0.0001) {
            Vector2D r_hat = position.normalized();
            Vector2D theta_hat(-r_hat.y, r_hat.x);  // perpendicular
            
            v_r = velocity.dot(r_hat);
            v_theta = velocity.dot(theta_hat);
            
            a_r = acceleration.dot(r_hat);
            a_theta = acceleration.dot(theta_hat);
        } else {
            v_r = v_theta = a_r = a_theta = 0;
        }
        
        // Total energy
        totalEnergy = kineticEnergy + potentialEnergy;
        
        // Total force
        totalForce = gravityForce + dragForce;
    }
};

#endif