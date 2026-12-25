/*
 * Plasticine Sculptor – Interactive Video Game Simulation
 * Built on the Plasticine Physics Engine (elastoplastic XPBD)
 *
 * Zero-dependency C++17. Console-based mini-game.
 * Goal: Sculpt the plasticine blob using directed forces.
 * Plasticity makes deformations permanent – just like real clay.
 *
 * Compile: g++ -O3 -std=c++17 plasticine_game.cpp -o plasticine_game
 * Run:    ./plasticine_game
 */

#include <iostream>
#include <vector>
#include <cmath>
#include <string>
#include <unordered_map>
#include <fstream>
#include <random>
#include <iomanip>
#include <sstream>
#include <thread>
#include <chrono>
#include <algorithm>

// ==========================================
// 1. CUSTOM MATH
// ==========================================
struct Vec3 {
    float x, y, z;
    Vec3(float x = 0, float y = 0, float z = 0) : x(x), y(y), z(z) {}

    Vec3 operator+(const Vec3& v) const { return Vec3(x + v.x, y + v.y, z + v.z); }
    Vec3 operator-(const Vec3& v) const { return Vec3(x - v.x, y - v.y, z - v.z); }
    Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
    Vec3 operator/(float s) const { return Vec3(x / s, y / s, z / s); }
    Vec3& operator+=(const Vec3& v) { x += v.x; y += v.y; z += v.z; return *this; }
    Vec3& operator-=(const Vec3& v) { x -= v.x; y -= v.y; z -= v.z; return *this; }

    float length() const { return std::sqrt(x * x + y * y + z * z); }
    float length_sq() const { return x * x + y * y + z * z; }
    Vec3 normalized() const {
        float len = length();
        return len > 1e-6f ? *this / len : Vec3(0, 0, 0);
    }
    float distance_to(const Vec3& v) const { return (*this - v).length(); }
    static Vec3 lerp(const Vec3& a, const Vec3& b, float t) { return a + (b - a) * t; }
};

// ==========================================
// 2. PARTICLE SYSTEM
// ==========================================
class ParticleSystem {
public:
    struct Particle {
        Vec3 pos, prev_pos, rest_pos, force;
        float mass = 1.0f;
        float inv_mass = 1.0f;
        bool fixed = false;

        Particle(Vec3 p, float m = 1.0f, bool is_fixed = false)
            : pos(p), prev_pos(p), rest_pos(p), mass(m), fixed(is_fixed) {
            inv_mass = fixed ? 0.0f : 1.0f / m;
        }
    };

    std::vector<Particle> particles;

    void initialize(int count = 64, float radius = 0.4f) {
        std::mt19937 gen(42);
        std::uniform_real_distribution<float> dist(0.0f, 1.0f);

        for (int i = 0; i < count; ++i) {
            float theta = dist(gen) * 2.0f * 3.14159265f;
            float phi = std::acos(2.0f * dist(gen) - 1.0f);
            float r = radius * std::cbrt(dist(gen));
            Vec3 p(
                r * std::sin(phi) * std::cos(theta),
                r * std::cos(phi) + 0.5f,   // lift it off the floor a bit
                r * std::sin(phi) * std::sin(theta)
            );
            particles.emplace_back(p, 1.0f);
        }
    }

    void apply_forces(Vec3 gravity) {
        for (auto& p : particles) {
            if (p.fixed) continue;
            p.force = gravity * p.mass;
        }
    }

    // Player "poke" – apply impulse to nearby particles
    void apply_poke(Vec3 center, float radius, Vec3 force) {
        for (auto& p : particles) {
            if (p.fixed) continue;
            float d = p.pos.distance_to(center);
            if (d < radius) {
                float falloff = 1.0f - (d / radius);
                p.force += force * falloff;
            }
        }
    }

    void integrate(float dt, float damping) {
        for (auto& p : particles) {
            if (p.fixed) {
                p.prev_pos = p.pos;
                continue;
            }
            Vec3 velocity = (p.pos - p.prev_pos) * damping;
            p.prev_pos = p.pos;
            p.pos += velocity + (p.force * p.inv_mass) * (dt * dt);
            p.force = Vec3(0, 0, 0);
        }
    }

    void resolve_floor(float floor_y, float friction) {
        for (auto& p : particles) {
            if (p.pos.y < floor_y) {
                p.pos.y = floor_y;
                Vec3 vel = p.pos - p.prev_pos;
                vel.y = 0.0f;
                vel = vel * (1.0f - friction);
                p.prev_pos = p.pos - vel;
            }
        }
    }

    // Bounding box for visualization / scoring
    void get_bounds(Vec3& min_b, Vec3& max_b) const {
        if (particles.empty()) return;
        min_b = max_b = particles[0].pos;
        for (const auto& p : particles) {
            min_b.x = std::min(min_b.x, p.pos.x); max_b.x = std::max(max_b.x, p.pos.x);
            min_b.y = std::min(min_b.y, p.pos.y); max_b.y = std::max(max_b.y, p.pos.y);
            min_b.z = std::min(min_b.z, p.pos.z); max_b.z = std::max(max_b.z, p.pos.z);
        }
    }
};

// ==========================================
// 3. CONSTRAINT SOLVER (XPBD)
// ==========================================
class ConstraintSolver {
public:
    struct DistanceConstraint {
        int i, j;
        float rest_length;
        float compliance = 0.00015f;
    };

    std::vector<DistanceConstraint> constraints;
    ParticleSystem* particles_ref = nullptr;

    void initialize(ParticleSystem& ps, float max_dist = 0.25f) {
        particles_ref = &ps;
        int n = static_cast<int>(ps.particles.size());
        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                float d = ps.particles[i].pos.distance_to(ps.particles[j].pos);
                if (d < max_dist) {
                    constraints.push_back({i, j, d, 0.00015f});
                }
            }
        }
    }

    void solve(float dt) {
        float alpha = dt * dt;
        for (auto& c : constraints) {
            auto& p1 = particles_ref->particles[c.i];
            auto& p2 = particles_ref->particles[c.j];

            Vec3 diff = p2.pos - p1.pos;
            float dist = diff.length();
            if (dist < 1e-6f) continue;

            float w1 = p1.inv_mass;
            float w2 = p2.inv_mass;
            float w_sum = w1 + w2;
            if (w_sum < 1e-8f) continue;

            float C = dist - c.rest_length;
            float compliance = alpha > 0.0f ? c.compliance / alpha : 0.0f;
            float lambda = -C / (w_sum + compliance);
            Vec3 correction = diff.normalized() * lambda;

            if (!p1.fixed) p1.pos -= correction * w1;
            if (!p2.fixed) p2.pos += correction * w2;
        }
    }
};

// ==========================================
// 4. PLASTICITY MODULE
// ==========================================
class PlasticityModule {
public:
    float yield_stress = 0.10f;
    float plastic_flow_rate = 0.28f;

    void apply(ParticleSystem& ps, ConstraintSolver& solver) {
        for (auto& c : solver.constraints) {
            auto& p1 = ps.particles[c.i];
            auto& p2 = ps.particles[c.j];
            float current = p1.pos.distance_to(p2.pos);
            float strain = std::abs(current - c.rest_length) / std::max(c.rest_length, 1e-5f);
            if (strain > yield_stress) {
                c.rest_length += (current - c.rest_length) * plastic_flow_rate;
            }
        }
    }
};

// ==========================================
// 5. SIMPLE ASCII RENDERER (2D projection)
// ==========================================
class AsciiRenderer {
public:
    static void draw(const ParticleSystem& ps, int width = 60, int height = 20) {
        Vec3 min_b, max_b;
        ps.get_bounds(min_b, max_b);

        // Add some padding
        float pad = 0.15f;
        min_b.x -= pad; max_b.x += pad;
        min_b.y -= pad; max_b.y += pad;

        float range_x = std::max(max_b.x - min_b.x, 0.01f);
        float range_y = std::max(max_b.y - min_b.y, 0.01f);

        std::vector<std::string> grid(height, std::string(width, ' '));

        for (const auto& p : ps.particles) {
            int col = static_cast<int>(((p.pos.x - min_b.x) / range_x) * (width - 1));
            int row = static_cast<int>(((max_b.y - p.pos.y) / range_y) * (height - 1)); // flip Y
            col = std::clamp(col, 0, width - 1);
            row = std::clamp(row, 0, height - 1);
            grid[row][col] = '@';
        }

        // Floor line
        int floor_row = static_cast<int>(((max_b.y - 0.0f) / range_y) * (height - 1));
        if (floor_row >= 0 && floor_row < height) {
            for (int c = 0; c < width; ++c) {
                if (grid[floor_row][c] == ' ') grid[floor_row][c] = '-';
            }
        }

        std::cout << "+" << std::string(width, '-') << "+\n";
        for (const auto& line : grid) {
            std::cout << "|" << line << "|\n";
        }
        std::cout << "+" << std::string(width, '-') << "+\n";
    }
};

// ==========================================
// 6. GAME STATE
// ==========================================
struct GameState {
    int score = 0;
    int moves = 0;
    float target_height = 1.2f;
    bool goal_reached = false;
    std::string last_action = "None";
};

// ==========================================
// 7. MAIN GAME LOOP
// ==========================================
int main() {
    ParticleSystem particles;
    ConstraintSolver solver;
    PlasticityModule plasticity;
    GameState game;

    particles.initialize(56, 0.38f);
    solver.initialize(particles);

    // Pin a few top particles so the blob has some structure
    for (int i = 0; i < 4 && i < (int)particles.particles.size(); ++i) {
        particles.particles[i].fixed = true;
    }

    const float dt = 1.0f / 60.0f;
    const int substeps = 6;
    const Vec3 gravity(0.0f, -9.81f, 0.0f);

    std::cout << "========================================\n";
    std::cout << "   PLASTICINE SCULPTOR – Mini Game\n";
    std::cout << "========================================\n";
    std::cout << "Shape the clay blob using forces.\n";
    std::cout << "Plasticity makes changes permanent!\n";
    std::cout << "Goal: Make the blob taller than " << game.target_height << " units.\n";
    std::cout << "========================================\n\n";

    // Simulated player actions sequence (demo mode)
    // In a full interactive version these would come from keyboard
    struct Action {
        int frame;
        Vec3 poke_center;
        Vec3 force;
        std::string name;
    };

    std::vector<Action> script = {
        {30,  Vec3(0.0f, 0.4f, 0.0f), Vec3(0.0f,  8.0f, 0.0f), "Push UP (center)"},
        {50,  Vec3(0.2f, 0.3f, 0.0f), Vec3(-6.0f, 4.0f, 0.0f), "Push LEFT-UP"},
        {70,  Vec3(-0.2f,0.3f, 0.0f), Vec3( 6.0f, 4.0f, 0.0f), "Push RIGHT-UP"},
        {90,  Vec3(0.0f, 0.6f, 0.0f), Vec3(0.0f, 10.0f,0.0f), "Strong UP"},
        {120, Vec3(0.0f, 0.2f, 0.0f), Vec3(0.0f, -3.0f,0.0f), "Light DOWN (settle)"},
        {150, Vec3(0.0f, 0.5f, 0.0f), Vec3(0.0f,  7.0f,0.0f), "Final stretch UP"},
    };

    int total_frames = 200;
    size_t script_idx = 0;

    for (int frame = 0; frame < total_frames; ++frame) {
        // Apply scripted player action
        if (script_idx < script.size() && frame == script[script_idx].frame) {
            particles.apply_poke(script[script_idx].poke_center, 0.35f, script[script_idx].force);
            game.last_action = script[script_idx].name;
            game.moves++;
            script_idx++;
        }

        // Physics substeps
        for (int s = 0; s < substeps; ++s) {
            particles.apply_forces(gravity);
            particles.integrate(dt / substeps, 0.97f);
            for (int i = 0; i < 4; ++i) solver.solve(dt / substeps);
            plasticity.apply(particles, solver);
            particles.resolve_floor(0.0f, 0.45f);
        }

        // Render every 10 frames
        if (frame % 10 == 0) {
            // Clear screen (ANSI)
            std::cout << "\033[2J\033[H";
            std::cout << "=== PLASTICINE SCULPTOR ===  Frame: " << frame << "\n";
            std::cout << "Last action: " << game.last_action << " | Moves: " << game.moves << "\n";

            Vec3 min_b, max_b;
            particles.get_bounds(min_b, max_b);
            float height = max_b.y - min_b.y;
            float width  = max_b.x - min_b.x;

            std::cout << "Height: " << std::fixed << std::setprecision(2) << height
                      << "  Width: " << width << "\n";

            if (height >= game.target_height && !game.goal_reached) {
                game.goal_reached = true;
                game.score += 1000;
                std::cout << "*** GOAL REACHED! Clay is tall enough! ***\n";
            }

            AsciiRenderer::draw(particles, 56, 16);

            std::cout << "\nControls (demo is scripted):\n";
            std::cout << "  The plasticity module is permanently changing rest lengths.\n";
            std::cout << "  Real clay behaviour: deformations stick.\n";

            // Small delay for visibility
            std::this_thread::sleep_for(std::chrono::milliseconds(80));
        }
    }

    // Final score
    Vec3 min_b, max_b;
    particles.get_bounds(min_b, max_b);
    float final_height = max_b.y - min_b.y;

    std::cout << "\n\n========== GAME OVER ==========\n";
    std::cout << "Final Height : " << final_height << "\n";
    std::cout << "Target       : " << game.target_height << "\n";
    std::cout << "Moves used   : " << game.moves << "\n";
    std::cout << "Score        : " << game.score + static_cast<int>(final_height * 100) << "\n";
    if (game.goal_reached) {
        std::cout << "SUCCESS – You sculpted a tall plasticine form!\n";
    } else {
        std::cout << "Try again – push upward more aggressively.\n";
    }
    std::cout << "===============================\n";

    // Optional: save final state
    std::ofstream out("sculpt_final.json");
    out << "{\n  \"height\": " << final_height << ",\n  \"particles\": [\n";
    for (size_t i = 0; i < particles.particles.size(); ++i) {
        const auto& p = particles.particles[i].pos;
        out << "    [" << p.x << ", " << p.y << ", " << p.z << "]";
        if (i + 1 < particles.particles.size()) out << ",";
        out << "\n";
    }
    out << "  ]\n}\n";
    out.close();
    std::cout << "Final particle positions saved to sculpt_final.json\n";

    return 0;
}
