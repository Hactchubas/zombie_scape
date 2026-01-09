# Zombie Scape - Usage Guide

A pure Rust library for AI simulation with maze generation, pathfinding, and agent behaviors.

## Current Status: Phase 1 Complete ✅

**Implemented:**
- ✅ Vector2D math primitives
- ✅ Graph representation (Node, Edge, WeightedGraph)
- ✅ Grid2D with coordinate conversions
- ✅ Recursive Backtracker maze generation
- ✅ 55 unit tests (all passing)
- ✅ Serialization support (serde/JSON)
- ✅ Visualization tooling

**Next Phase:** Pathfinding (A*, Dijkstra)

## Quick Start

### 1. Build the library

```bash
cargo build --release
cargo test  # Run 55 unit tests
```

### 2. Generate a maze

```bash
# Create a 15x15 maze with seed 12345
cargo run --example export_maze -- --width 15 --height 15 --seed 12345 > maze.json
```

### 3. Visualize the maze

1. Open `viewer/maze_viewer.html` in your browser
2. Click "Choose File" and load `maze.json`
3. Toggle visualization layers:
   - **Grid**: Shows walls (black) vs walkable cells (white)
   - **Graph**: Shows connections between nodes (blue lines)
   - **Nodes**: Shows intersections, dead ends, and exit (colored dots)

## Library Usage

```rust
use zombie_scape::{RecursiveBacktracker, MazeGenerator};

// Create maze generator
let mut generator = RecursiveBacktracker::new_seeded(20, 20, 1.0, 12345);

// Generate maze (returns both Grid2D and WeightedGraph)
let (grid, graph) = generator.generate();

// Query grid
println!("Walkable: {}", grid.is_walkable(position));

// Query graph
let exit_nodes = graph.nodes_of_type(NodeType::Exit);
let neighbors = graph.get_neighbors(node_id);
```

## Maze Generator Options

```bash
cargo run --example export_maze -- [OPTIONS]

Options:
  --width, -w <N>     Maze width (default: 15)
  --height, -h <N>    Maze height (default: 15)
  --seed, -s <N>      Random seed for reproducibility (default: 42)
  --random            Use random seed instead of fixed
```

### Examples

```bash
# Small maze for debugging
cargo run --example export_maze -- -w 10 -h 10 -s 999 > small.json

# Large maze for performance testing
cargo run --example export_maze -- -w 50 -h 50 -s 777 > large.json

# Wide maze
cargo run --example export_maze -- -w 30 -h 15 > wide.json

# Random seed
cargo run --example export_maze -- --random > random.json
```

## Architecture

### Separation of Concerns

**Library (`src/`):** Pure simulation logic, no rendering
- Types: Vector2D, Node, Edge, NodeId
- Maze: Grid2D, WeightedGraph, RecursiveBacktracker
- *Future:* Pathfinding (A*, Dijkstra), Steering, AI (BT, FSM, Fuzzy)

**Examples (`examples/`):** Data export utilities
- `export_maze.rs`: Generate maze → JSON

**Viewer (`viewer/`):** Visualization (HTML/JS)
- Canvas rendering
- No dependencies on library internals

### Why This Design?

✅ Library can run headless (servers, CI/CD)
✅ Easy to integrate with any frontend (web, Unity, Godot)
✅ JSON output can be used by other tools
✅ Fast iteration: change maze, reload browser

## Data Structures

### Grid2D
- 2D array representation for spatial queries
- Cell types: Wall, Walkable
- Coordinate conversions (grid ↔ world space)
- Used for: LOS checks, collision detection

### WeightedGraph
- Adjacency list representation for pathfinding
- Auto-incrementing NodeId generation
- Bidirectional edges with Euclidean distance weights
- Spatial queries: `node_at_position()`, `nodes_within_radius()`

### Node Types
- **Intersection:** 3+ connections (decision points)
- **Corridor:** 2 connections (hallways)
- **DeadEnd:** 1 connection (potential traps)
- **Exit:** Goal location for fugitive

## Testing

```bash
# Run all tests
cargo test

# Run specific module tests
cargo test maze::grid
cargo test maze::graph
cargo test maze::generator

# Release build with optimizations
cargo build --release
```

## JSON Output Format

```json
{
  "metadata": {
    "width": 15,
    "height": 15,
    "cell_size": 1.0,
    "seed": 12345,
    "node_count": 113,
    "edge_count": 224
  },
  "grid": {
    "cells": [["wall", "walkable", ...], ...]
  },
  "graph": {
    "nodes": [
      {"id": 0, "x": 0.5, "y": 0.5, "node_type": "intersection"}
    ],
    "edges": [
      {"from": 0, "to": 1, "weight": 1.0}
    ]
  }
}
```

## Troubleshooting

**Compilation errors with rand**
- Make sure you have rand 0.9+ in Cargo.toml
- Run `cargo update` to refresh dependencies

**Maze looks empty in viewer**
- Check the JSON is valid: `cat maze.json | jq .`
- Try a larger maze: `--width 20 --height 20`
- Check browser console (F12) for errors

**Tests failing**
- Run `cargo clean` then `cargo test`
- Check you're using Rust 1.70+: `rustc --version`

## Next Steps

See `PLANNING.md` for the full implementation roadmap. Phase 2 will add:
- A* pathfinding (heuristic-guided, optimal)
- Dijkstra pathfinding (guaranteed shortest path)
- Path visualization in the viewer

For detailed visualization guide, see `viewer/README.md`.
