// ============================================================================
// CelestialBody.h - For N-body gravitational simulation
// ============================================================================
#ifndef CELESTIAL_BODY_H
#define CELESTIAL_BODY_H

#include "Vector2D.h"
#include <string>

struct CelestialBody {
    std::string name;
    double mass;           // kg
    double radius;         // m (for collision detection)
    
    Vector2D position;     // m
    Vector2D velocity;     // m/s
    Vector2D acceleration; // m/s^2
    Vector2D force;        // N (accumulated)
    
    CelestialBody(std::string n, double m, double r, Vector2D pos, Vector2D vel)
        : name(n), mass(m), radius(r), position(pos), velocity(vel),
          acceleration(0, 0), force(0, 0) {}
    
    double getKineticEnergy() const {
        return 0.5 * mass * velocity.magnitudeSquared();
    }
    
    double getPotentialEnergy(const CelestialBody& other, double G) const {
        double r = (position - other.position).magnitude();
        if (r < 0.0001) return 0;
        return -G * mass * other.mass / r;
    }
};

struct CelestialState {
    double time;
    std::vector<CelestialBody> bodies;
    double totalKE;
    double totalPE;
    double totalEnergy;
    Vector2D centerOfMass;
    Vector2D totalMomentum;
};

#endif

// ============================================================================
// NBodySimulator.h - Process 2: Gravitational N-body Simulation
// ============================================================================
#ifndef NBODY_SIMULATOR_H
#define NBODY_SIMULATOR_H

#include "CelestialBody.h"
#include <vector>
#include <fstream>
#include <iomanip>

class NBodySimulator {
private:
    const double G = 6.67430e-11;  // Gravitational constant (m^3 kg^-1 s^-2)
    
    std::vector<CelestialBody> bodies;
    std::vector<CelestialState> timeline;
    
    void calculateGravitationalForces() {
        // Clear forces
        for (auto& body : bodies) {
            body.force = Vector2D(0, 0);
        }
        
        // Calculate pairwise forces
        for (size_t i = 0; i < bodies.size(); i++) {
            for (size_t j = i + 1; j < bodies.size(); j++) {
                Vector2D r = bodies[j].position - bodies[i].position;
                double distance = r.magnitude();
                
                // Prevent singularity
                if (distance < (bodies[i].radius + bodies[j].radius)) {
                    distance = bodies[i].radius + bodies[j].radius;
                }
                
                // F = G * m1 * m2 / r^2
                double forceMag = G * bodies[i].mass * bodies[j].mass 
                                / (distance * distance);
                
                Vector2D forceDir = r.normalized();
                Vector2D force = forceDir * forceMag;
                
                // Newton's third law
                bodies[i].force += force;
                bodies[j].force = bodies[j].force - force;
            }
        }
        
        // Calculate accelerations (F = ma)
        for (auto& body : bodies) {
            body.acceleration = body.force / body.mass;
        }
    }
    
    CelestialState captureState(double time) {
        CelestialState state;
        state.time = time;
        state.bodies = bodies;
        
        // Calculate total kinetic energy
        state.totalKE = 0;
        for (const auto& body : bodies) {
            state.totalKE += body.getKineticEnergy();
        }
        
        // Calculate total potential energy
        state.totalPE = 0;
        for (size_t i = 0; i < bodies.size(); i++) {
            for (size_t j = i + 1; j < bodies.size(); j++) {
                state.totalPE += bodies[i].getPotentialEnergy(bodies[j], G);
            }
        }
        
        state.totalEnergy = state.totalKE + state.totalPE;
        
        // Center of mass
        Vector2D com(0, 0);
        double totalMass = 0;
        for (const auto& body : bodies) {
            com += body.position * body.mass;
            totalMass += body.mass;
        }
        state.centerOfMass = com / totalMass;
        
        // Total momentum
        state.totalMomentum = Vector2D(0, 0);
        for (const auto& body : bodies) {
            state.totalMomentum += body.velocity * body.mass;
        }
        
        return state;
    }
    
public:
    void addBody(const CelestialBody& body) {
        bodies.push_back(body);
    }
    
    void simulate(double duration, double dt) {
        timeline.clear();
        
        for (double t = 0; t <= duration; t += dt) {
            // Save current state
            timeline.push_back(captureState(t));
            
            // Calculate forces
            calculateGravitationalForces();
            
            // Integrate (Velocity Verlet for better energy conservation)
            // Update positions
            for (auto& body : bodies) {
                body.position += body.velocity * dt + body.acceleration * (0.5 * dt * dt);
            }
            
            // Calculate new accelerations
            calculateGravitationalForces();
            
            // Update velocities
            for (size_t i = 0; i < bodies.size(); i++) {
                Vector2D oldAccel = timeline.back().bodies[i].acceleration;
                bodies[i].velocity += (oldAccel + bodies[i].acceleration) * (0.5 * dt);
            }
        }
        
        // Final state
        timeline.push_back(captureState(duration));
    }
    
    const std::vector<CelestialState>& getTimeline() const {
        return timeline;
    }
    
    void printResults(std::ostream& out) const {
        out << "\n---------------------------------------------------------------------\n";
        out << "|            N-BODY GRAVITATIONAL SIMULATION RESULTS                  |\n";
        out << "---------------------------------------------------------------------\n\n";
        
        out << "System Configuration:\n";
        out << "  Number of bodies: " << bodies.size() << "\n";
        out << "  Gravitational constant: " << G << " m^3/(kg*s^2)\n\n";
        
        out << "Bodies:\n";
        for (const auto& body : bodies) {
            out << "  • " << body.name << "\n";
            out << "    Mass: " << body.mass << " kg\n";
            out << "    Radius: " << body.radius << " m\n";
            out << "    Initial position: (" << body.position.x << ", " 
                << body.position.y << ") m\n";
            out << "    Initial velocity: (" << body.velocity.x << ", " 
                << body.velocity.y << ") m/s\n\n";
        }
        
        out << "---------------------------------------------------------------------\n";
        out << "Time Data Points: " << timeline.size() << "\n";
        out << "---------------------------------------------------------------------\n\n";
        
        // Conservation checks
        if (!timeline.empty()) {
            const auto& first = timeline.front();
            const auto& last = timeline.back();
            
            out << "Conservation Analysis:\n";
            out << std::fixed << std::setprecision(6);
            out << "  Initial total energy: " << first.totalEnergy << " J\n";
            out << "  Final total energy: " << last.totalEnergy << " J\n";
            out << "  Energy drift: " << std::abs(last.totalEnergy - first.totalEnergy) 
                << " J (" << (std::abs(last.totalEnergy - first.totalEnergy) / 
                   std::abs(first.totalEnergy) * 100) << "%)\n\n";
            
            out << "  Initial momentum: (" << first.totalMomentum.x << ", " 
                << first.totalMomentum.y << ") kg·m/s\n";
            out << "  Final momentum: (" << last.totalMomentum.x << ", " 
                << last.totalMomentum.y << ") kg·m/s\n";
            out << "  Momentum drift: " << (last.totalMomentum - first.totalMomentum).magnitude() 
                << " kg·m/s\n\n";
        }
    }
    
    void exportCSV(const std::string& filename) const {
        std::ofstream file(filename);
        
        // Header
        file << "time";
        for (const auto& body : bodies) {
            file << "," << body.name << "_x," << body.name << "_y"
                 << "," << body.name << "_vx," << body.name << "_vy"
                 << "," << body.name << "_ax," << body.name << "_ay"
                 << "," << body.name << "_fx," << body.name << "_fy"
                 << "," << body.name << "_KE";
        }
        file << ",total_KE,total_PE,total_E,com_x,com_y,momentum_x,momentum_y\n";
        
        // Data
        for (const auto& state : timeline) {
            file << state.time;
            for (const auto& body : state.bodies) {
                file << "," << body.position.x << "," << body.position.y
                     << "," << body.velocity.x << "," << body.velocity.y
                     << "," << body.acceleration.x << "," << body.acceleration.y
                     << "," << body.force.x << "," << body.force.y
                     << "," << body.getKineticEnergy();
            }
            file << "," << state.totalKE << "," << state.totalPE << "," << state.totalEnergy
                 << "," << state.centerOfMass.x << "," << state.centerOfMass.y
                 << "," << state.totalMomentum.x << "," << state.totalMomentum.y << "\n";
        }
        
        file.close();
        std::cout << "Data exported to " << filename << "\n";
    }
};

#endif