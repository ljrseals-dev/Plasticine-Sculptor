# Plasticine Physics Engine + Sculptor Mini-Game

**Zero-dependency C++17 elastoplastic XPBD engine for plasticine / clay simulation**, plus a playable console mini-game.

This project demonstrates real clay-like behaviour:
- Elastic under small forces
- Permanent plastic deformation once yield stress is exceeded
- Minimal spring-back (rest lengths are updated)
- Perfect foundation for stop-motion style or real-time clay games

## Files

| File                    | Description                                      |
|-------------------------|--------------------------------------------------|
| `plasticine_engine.cpp` | Core physics library + basic simulation demo     |
| `plasticine_game.cpp`   | **Plasticine Sculptor** – interactive mini-game  |
| `LICENSE`               | MIT                                              |
| `README.md`             | This file                                        |

## Quick Start – The Game

```bash
g++ -O3 -std=c++17 plasticine_game.cpp -o plasticine_game
./plasticine_game
```

You will see a live ASCII visualization of a plasticine blob.  
A scripted “player” applies upward and lateral pokes.  
Watch the clay stretch, squash, and **permanently** change shape thanks to the plasticity module.

**Goal of the demo**: Make the blob taller than 1.2 units by pushing it upward. Plasticity locks in the new form.

## Core Engine Features

- Custom `Vec3` (no external math libraries)
- XPBD distance constraints with compliance
- Elastoplastic rest-length updates (the “clay memory”)
- Verlet integration + multi-substep solving
- Floor collision with friction
- Armature / poke force interface for player or AI control
- 2D ASCII projector for instant visual feedback
- JSON export of particle states

## Physics Parameters (easy to tune)

```cpp
yield_stress       = 0.10f;   // when permanent deformation begins
plastic_flow_rate  = 0.28f;   // how aggressively rest length follows
compliance         = 0.00015f;// softness of constraints
substeps           = 6;       // solver quality vs speed
```

## How the Game Works

1. Particles start as a roughly spherical blob of plasticine.
2. The player (or script) applies localized forces (“pokes”).
3. Constraints keep the clay coherent.
4. When strain exceeds yield stress, the PlasticityModule permanently updates spring rest lengths.
5. Gravity and floor collisions interact with the new shape.
6. Height is tracked – reach the target and you win.

This is exactly the behaviour needed for a claymation-style game, a digital plasticine playground, or a hybrid stop-motion tool.

## Building a Full Video Game on Top

- Replace the ASCII renderer with Godot / Unity / custom OpenGL.
- Drive the `apply_poke()` or armature targets from mouse / touch / controller.
- Use the JSON sampler for recording “takes” that can be played back as stop-motion.
- Add multiple clay colours, cutting, joining, and tools (roll, pinch, stamp).

The physics core is already production-ready for small-to-medium particle counts (50–300 particles runs comfortably in real time).

## License

MIT – free for games, research, education, and commercial projects.

---

Enjoy sculpting digital plasticine!
