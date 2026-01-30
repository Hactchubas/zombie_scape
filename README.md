# Zombie Scape

A Rust library for simulating a chase game where a fugitive tries to escape a maze while being hunted by zombies. Built as a project for Computational Intelligence Applied to Games.

This is the core library that handles all the game logic, AI, and simulation. If you want to run actual game sessions over WebSocket, check out [zombie_scape_server](https://github.com/Hactchubas/zombie_scape_server) which depends on this library.

## What it does

The library simulates a maze environment where:
- A **fugitive** tries to reach the exit using A* pathfinding
- **Zombies** patrol the maze and chase the fugitive when they spot them
- Both use steering behaviors for smooth movement
- Zombies have a finite state machine (Wander/Pursuit states)
- Everyone has cone-based vision with line-of-sight checks

## AI Techniques

- **Pathfinding**: A* for the fugitive (optimized for known goal), Dijkstra for zombies (exploring to last known position)
- **Steering Behaviors**: Seek, Flee, Pursuit, Evade, and Wander based on Reynolds' work
- **Finite State Machine**: Zombies switch between wandering and pursuing based on what they see
- **Vision System**: Cone-shaped field of view with wall occlusion via ray-casting

## Project Structure

```
src/
├── types/          # Vector2D, Node, NodeId
├── traits/         # MazeGenerator trait and others
├── maze/           # Grid, Graph, and maze generation (Recursive Backtracker)
├── pathfinding/    # A* and Dijkstra implementations
├── steering/       # Movement behaviors
├── ic/             # AI techniques (FSM, stubs for BT and Fuzzy)
├── agents/         # Fugitive and Zombie logic
├── game_state.rs   # Main simulation loop
└── lib.rs          # Public API
```

## Usage

Add to your `Cargo.toml`:

```toml
[dependencies]
zombie_scape = { git = "https://github.com/Hactchubas/zombie_scape" }
```

Basic example:

```rust
use zombie_scape::{GameState, GameConfig};

fn main() {
    let config = GameConfig {
        maze_width: 15,
        maze_height: 15,
        zombie_count: 3,
        ..Default::default()
    };

    let mut game = GameState::new(config);

    // Run simulation
    loop {
        game.step(0.016); // ~60 FPS timestep

        match game.status {
            GameStatus::Won => {
                println!("Fugitive escaped!");
                break;
            }
            GameStatus::Captured => {
                println!("Fugitive was caught!");
                break;
            }
            _ => {}
        }
    }
}
```

## Running Tests

```bash
cargo test
```

There are 7 integration tests covering escape scenarios, capture scenarios, state transitions, and performance baselines.

## Visualizing Mazes

The `viewer/` folder has a simple HTML page to view exported mazes:

```bash
cargo run --example export_maze -- -w 20 -h 20 > maze.json
# Then open viewer/maze_viewer.html and load the JSON
```

## Related

- [zombie_scape_server](https://github.com/Hactchubas/zombie_scape_server) - WebSocket server that uses this library to run game sessions. The server depends on this library, not the other way around.
