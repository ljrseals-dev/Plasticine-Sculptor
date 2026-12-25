#include <iostream>
#include <vector>
#include <cmath>
#include <string>
#include <unordered_map>
#include <fstream>
#include <random>
#include <iomanip>
#include <sstream>

// ==========================================
// 1. CUSTOM MATH (No dependencies)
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

    void initialize(int count = 48, float radius = 0.35f) {
        std::mt19937 gen(1337); // Fixed seed for reproducibility
        std::uniform_real_distribution<float> dist(0.0f, 1.0f);

        for (int i = 0; i < count; ++i) {
            float theta = dist(gen) * 2.0f * 3.14159265f;
            float phi = std::acos(2.0f * dist(gen) - 1.0f);
            float r = radius * std::cbrt(dist(gen));
            Vec3 p(r * std::sin(phi) * std::cos(theta),
                  r * std::cos(phi),
                  r * std::sin(phi) * std::sin(theta));
            particles.emplace_back(p, 1.0f);
        }
    }

    void apply_forces(Vec3 gravity, float damping, float dt) {
        for (auto& p : particles) {
            if (p.fixed) continue;
            p.force = gravity * p.mass;
        }
    }

    void integrate(float dt, float global_damping) {
        for (auto& p : particles) {
            if (p.fixed) {
                p.prev_pos = p.pos;
                continue;
            }
            Vec3 velocity = (p.pos - p.prev_pos) * global_damping;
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
};

// ==========================================
// 3. CONSTRAINT SOLVER (XPBD)
// ==========================================
class ConstraintSolver {
public:
    struct DistanceConstraint {
        int i, j;
        float rest_length;
        float compliance = 0.0001f;
    };

    std::vector<DistanceConstraint> constraints;
    ParticleSystem* particles_ref = nullptr;

    void initialize(ParticleSystem& ps) {
        particles_ref = &ps;
        float max_dist = 0.22f;
        int n = static_cast<int>(ps.particles.size());

        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                float d = ps.particles[i].pos.distance_to(ps.particles[j].pos);
                if (d < max_dist) {
                    constraints.push_back({i, j, d, 0.0001f});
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
    float yield_stress = 0.12f;
    float plastic_flow_rate = 0.35f;

    void apply(ParticleSystem& ps, ConstraintSolver& solver) {
        for (auto& c : solver.constraints) {
            auto& p1 = ps.particles[c.i];
            auto& p2 = ps.particles[c.j];

            float current = p1.pos.distance_to(p2.pos);
            float strain = std::abs(current - c.rest_length) / std::max(c.rest_length, 1e-5f);

            if (strain > yield_stress) {
                // Permanent plastic flow - update rest length
                c.rest_length = c.rest_length + (current - c.rest_length) * plastic_flow_rate;
            }
        }
    }
};

// ==========================================
// 5. ARMATURE CONSTRAINTS
// ==========================================
class ArmatureConstraints {
public:
    std::unordered_map<std::string, Vec3> targets;
    std::unordered_map<std::string, std::vector<int>> pinned_particles;

    void set_target(const std::string& bone, Vec3 pos) {
        targets[bone] = pos;
    }

    void apply_targets(ParticleSystem& ps, float dt) {
        for (const auto& pair : targets) {
            const std::string& bone = pair.first;
            Vec3 target = pair.second;

            if (pinned_particles.find(bone) != pinned_particles.end()) {
                for (int idx : pinned_particles[bone]) {
                    auto& p = ps.particles[idx];
                    p.pos = Vec3::lerp(p.pos, target, 0.4f);
                }
            }
        }
    }
};

// ==========================================
// 6. STOP-MOTION SAMPLER
// ==========================================
class StopMotionSampler {
public:
    int output_fps = 24;
    float accumulator = 0.0f;
    int current_frame = 0;
    std::vector<std::string> recorded_keyframes;

    void sample_if_needed(ParticleSystem& ps, float delta) {
        float frame_time = 1.0f / output_fps;
        accumulator += delta;

        if (accumulator >= frame_time) {
            accumulator -= frame_time;
            record_frame(ps);
            current_frame++;
        }
    }

    void save_json() {
        std::ofstream file("plasticine_take.json");
        file << "[\n";
        for (size_t i = 0; i < recorded_keyframes.size(); ++i) {
            file << recorded_keyframes[i];
            if (i < recorded_keyframes.size() - 1) file << ",";
            file << "\n";
        }
        file << "]\n";
        file.close();
        std::cout << "[Sampler] Saved " << recorded_keyframes.size() << " keyframes to plasticine_take.json\n";
    }

private:
    void record_frame(ParticleSystem& ps) {
        std::ostringstream ss;
        ss << "  {\n    \"frame\": " << current_frame << ",\n    \"positions\": [\n";
        
        for (size_t i = 0; i < ps.particles.size(); ++i) {
            const auto& p = ps.particles[i].pos;
            ss << "      [" << std::fixed << std::setprecision(3) << p.x << ", " 
               << p.y << ", " << p.z << "]";
            if (i < ps.particles.size() - 1) ss << ",";
            ss << "\n";
        }
        ss << "    ]\n  }";
        recorded_keyframes.push_back(ss.str());
    }
};

// ==========================================
// 7. PLASTICINE BODY (Root Orchestrator)
// ==========================================
class PlasticineBody {
public:
    int substeps = 8;
    float physics_hz = 120.0f;
    Vec3 gravity = Vec3(0, -9.81f, 0);
    float global_damping = 0.985f;

    ParticleSystem particles;
    ConstraintSolver solver;
    PlasticityModule plasticity;
    ArmatureConstraints armature;
    StopMotionSampler sampler;

    void ready() {
        particles.initialize();
        solver.initialize(particles);
        
        // Pin the top 5 particles to simulate a hanging character / grape blob
        for (int i = 0; i < 5 && i < static_cast<int>(particles.particles.size()); ++i) {
            particles.particles[i].fixed = true;
            armature.pinned_particles["body"].push_back(i);
            armature.set_target("body", particles.particles[i].pos);
        }
    }

    void physics_process(float delta) {
        float fixed_dt = 1.0f / physics_hz;
        static float time_accumulator = 0.0f;
        time_accumulator += delta;

        while (time_accumulator >= fixed_dt) {
            substep(fixed_dt);
            time_accumulator -= fixed_dt;
        }
        sampler.sample_if_needed(particles, delta);
    }

private:
    void substep(float dt) {
        // 1. External forces & Armature
        particles.apply_forces(gravity, global_damping, dt);
        armature.apply_targets(particles, dt);

        // 2. Verlet prediction
        particles.integrate(dt, global_damping);

        // 3. Constraint solve
        for (int i = 0; i < substeps; ++i) {
            solver.solve(dt);
        }

        // 4. Plasticity
        plasticity.apply(particles, solver);

        // 5. Collisions (floor at y=0)
        particles.resolve_floor(0.0f, 0.4f);
    }
};

// ==========================================
// 8. MAIN (Simulation Loop)
// ==========================================
int main() {
    PlasticineBody body;
    body.ready();

    std::cout << "Starting Plasticine Simulation (24 FPS Stop-Motion)...\n";
    std::cout << "Particles: " << body.particles.particles.size() << "\n";
    std::cout << "Constraints: " << body.solver.constraints.size() << "\n\n";

    // Simulate ~2 seconds at 60 FPS (120 frames)
    // Animator slowly pulls the pinned body downward
    for (int frame = 0; frame < 120; ++frame) {
        float delta_time = 1.0f / 60.0f;
        
        if (frame > 20 && frame < 80) {
            Vec3 current_target = body.armature.targets["body"];
            current_target.y -= 0.005f;
            body.armature.set_target("body", current_target);
        }

        body.physics_process(delta_time);
    }

    // Export the stop-motion keyframes
    body.sampler.save_json();

    std::cout << "\nSimulation complete.\n";
    return 0;
}
