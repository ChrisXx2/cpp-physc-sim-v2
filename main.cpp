#include <iostream>
#include <iomanip>
#include <fstream>
#include "Vector2D.h"
#include "PhysicsState.h"
#include "SurfaceProjectileSimulator.h"
#include "NBodySimulator.h"

void printMenu() {
    std::cout << "|           PHYSICS SIMULATOR                 |\n";
    std::cout << "Choose simulation type:\n";
    std::cout << "  1. Surface Projectile (gravity + air drag)\n";
    std::cout << "  2. Celestial Bodies (N-body gravitational system)\n";
    std::cout << "  3. Exit\n\n";
    std::cout << "Enter choice: ";
}

void runSurfaceProjectile() {
    std::cout << "         SURFACE PROJECTILE CONFIGURATION\n";
    
    // Planet parameters
    double gravity, dragCoeff, airDensity;
    std::cout << "Planet Parameters:\n";
    std::cout << "  Gravity (m/s^2) [Earth=9.81, Mars=3.71, Moon=1.62]: ";
    std::cin >> gravity;
    std::cout << "  Air density (kg/m^3) [Earth=1.225, Mars=0.020, Vacuum=0]: ";
    std::cin >> airDensity;
    std::cout << "  Drag coefficient [Sphere=0.47, Cube=1.05]: ";
    std::cin >> dragCoeff;
    
    // Particle parameters
    double mass, radius;
    std::cout << "\nParticle Parameters:\n";
    std::cout << "  Mass (kg): ";
    std::cin >> mass;
    std::cout << "  Radius (m): ";
    std::cin >> radius;
    
    // Initial conditions
    double x0, y0, vx0, vy0;
    std::cout << "\nInitial Conditions:\n";
    std::cout << "  Initial X position (m): ";
    std::cin >> x0;
    std::cout << "  Initial Y position (m): ";
    std::cin >> y0;
    std::cout << "  Initial X velocity (m/s): ";
    std::cin >> vx0;
    std::cout << "  Initial Y velocity (m/s): ";
    std::cin >> vy0;
    
    // Simulation parameters
    double duration, dt;
    std::cout << "\nSimulation Parameters:\n";
    std::cout << "  Duration (s): ";
    std::cin >> duration;
    std::cout << "  Time step (s) [recommended: 0.001-0.01]: ";
    std::cin >> dt;
    
    // Run simulation
    std::cout << "\n Running simulation...\n";
    SurfaceProjectileSimulator sim(
        gravity, dragCoeff, airDensity,
        mass, radius,
        Vector2D(x0, y0), Vector2D(vx0, vy0)
    );
    
    sim.simulate(duration, dt);
    
    // Display results
    sim.printResults(std::cout);
    
    // Show sample data points
    const auto& timeline = sim.getTimeline();
    std::cout << "\n Sample Data Points (every 10th):\n";
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "\n-------------------------------------------------------------------\n";
    std::cout << "|  Time  |   Pos X   |   Pos Y   |   Vel X   |   Vel Y   |  Energy  |\n";
    std::cout << "|  (s)   |    (m)    |    (m)    |   (m/s)   |   (m/s)   |   (J)    |\n";
    std::cout << "---------------------------------------------------------------------\n";
    
    for (size_t i = 0; i < timeline.size(); i += std::max(1, (int)(timeline.size() / 10))) {
        const auto& s = timeline[i];
        std::cout << "| " << std::setw(6) << s.time 
                  << " | " << std::setw(9) << s.position.x
                  << " | " << std::setw(9) << s.position.y
                  << " | " << std::setw(9) << s.velocity.x
                  << " | " << std::setw(9) << s.velocity.y
                  << " | " << std::setw(8) << s.totalEnergy
                  << " |\n";
    }
    std::cout << "---------------------------------------------------------------------\n";
    
    // Export option
    std::cout << "\n Export full data to CSV? (y/n): ";
    char choice;
    std::cin >> choice;
    if (choice == 'y' || choice == 'Y') {
        std::string filename;
        std::cout << "Enter filename (e.g., projectile.csv): ";
        std::cin >> filename;
        sim.exportCSV(filename);
    }
}

void runNBodySimulation() {
    std::cout << "\n---------------------------------------------------------------------\n";
    std::cout << "         GRAVITATIONAL CONFIGURATION\n";
    std::cout << "---------------------------------------------------------------------\n\n";
    
    std::cout << "Choose preset or custom:\n";
    std::cout << "  1. Earth-Moon system\n";
    std::cout << "  2. Sun-Earth-Mars system\n";
    std::cout << "  3. Binary star system\n";
    std::cout << "  4. Three-body problem\n";
    std::cout << "  5. Custom configuration\n";
    std::cout << "\nEnter choice: ";
    
    int preset;
    std::cin >> preset;
    
    NBodySimulator sim;
    
    switch (preset) {
        case 1: { // Earth-Moon
            // Simplified circular orbit
            double earth_mass = 5.972e24;  // kg
            double moon_mass = 7.342e22;   // kg
            double distance = 384400e3;    // m
            
            // Place Earth at origin
            sim.addBody(CelestialBody("Earth", earth_mass, 6.371e6, 
                                     Vector2D(0, 0), Vector2D(0, 0)));
            
            // Moon in circular orbit
            double orbital_speed = std::sqrt(6.67430e-11 * earth_mass / distance);
            sim.addBody(CelestialBody("Moon", moon_mass, 1.737e6,
                                     Vector2D(distance, 0), Vector2D(0, orbital_speed)));
            break;
        }
        case 2: { // Sun-Earth-Mars
            double sun_mass = 1.989e30;
            double earth_mass = 5.972e24;
            double mars_mass = 6.39e23;
            
            sim.addBody(CelestialBody("Sun", sun_mass, 6.96e8,
                                     Vector2D(0, 0), Vector2D(0, 0)));
            
            // Earth at 1 AU
            double earth_dist = 1.496e11;
            double earth_speed = 29780;  // m/s
            sim.addBody(CelestialBody("Earth", earth_mass, 6.371e6,
                                     Vector2D(earth_dist, 0), Vector2D(0, earth_speed)));
            
            // Mars at 1.52 AU
            double mars_dist = 2.279e11;
            double mars_speed = 24070;  // m/s
            sim.addBody(CelestialBody("Mars", mars_mass, 3.390e6,
                                     Vector2D(mars_dist, 0), Vector2D(0, mars_speed)));
            break;
        }
        case 3: { // Binary star
            double star_mass = 1.989e30;
            double separation = 1e11;  // 100 million km
            double orbital_speed = std::sqrt(6.67430e-11 * star_mass / separation);
            
            sim.addBody(CelestialBody("Star1", star_mass, 6.96e8,
                                     Vector2D(-separation/2, 0), Vector2D(0, -orbital_speed/2)));
            sim.addBody(CelestialBody("Star2", star_mass, 6.96e8,
                                     Vector2D(separation/2, 0), Vector2D(0, orbital_speed/2)));
            break;
        }
        case 4: { // Three-body (figure-8 orbit - challenging!)
            double mass = 1e24;
            sim.addBody(CelestialBody("Body1", mass, 1e6,
                                     Vector2D(-1e8, 0), Vector2D(0, -5000)));
            sim.addBody(CelestialBody("Body2", mass, 1e6,
                                     Vector2D(1e8, 0), Vector2D(0, -5000)));
            sim.addBody(CelestialBody("Body3", mass, 1e6,
                                     Vector2D(0, 1.732e8), Vector2D(0, 10000)));
            break;
        }
        case 5: { // Custom
            int numBodies;
            std::cout << "\nEnter number of bodies: ";
            std::cin >> numBodies;
            
            for (int i = 0; i < numBodies; i++) {
                std::cout << "\n--- Body " << (i+1) << " ---\n";
                std::string name;
                double mass, radius, x, y, vx, vy;
                
                std::cout << "Name: ";
                std::cin >> name;
                std::cout << "Mass (kg): ";
                std::cin >> mass;
                std::cout << "Radius (m): ";
                std::cin >> radius;
                std::cout << "Position X (m): ";
                std::cin >> x;
                std::cout << "Position Y (m): ";
                std::cin >> y;
                std::cout << "Velocity X (m/s): ";
                std::cin >> vx;
                std::cout << "Velocity Y (m/s): ";
                std::cin >> vy;
                
                sim.addBody(CelestialBody(name, mass, radius,
                                         Vector2D(x, y), Vector2D(vx, vy)));
            }
            break;
        }
    }
    
    // Simulation parameters
    double duration, dt;
    std::cout << "\nSimulation Parameters:\n";
    std::cout << "  Duration (s): ";
    std::cin >> duration;
    std::cout << "  Time step (s) [larger bodies need larger steps, e.g., 3600 for orbits]: ";
    std::cin >> dt;
    
    // Run simulation
    std::cout << "\n Running N-body simulation...\n";
    sim.simulate(duration, dt);
    
    // Display results
    sim.printResults(std::cout);
    
    // Export option
    std::cout << "\n Export full data to CSV? (y/n): ";
    char choice;
    std::cin >> choice;
    if (choice == 'y' || choice == 'Y') {
        std::string filename;
        std::cout << "Enter filename with .csv at the end: ";
        std::cin >> filename;
        sim.exportCSV(filename);
    }
}

int main() {
    while (true) {
        printMenu();
        
        int choice;
        std::cin >> choice;
        
        if (choice == 1) {
            runSurfaceProjectile();
        } else if (choice == 2) {
            runNBodySimulation();
        } else if (choice == 3) {
            std::cout << "\n exiting...\n";
            break;
        } else {
            std::cout << "\n Invalid input.\n";
        }
    }
    
    return 0;
}