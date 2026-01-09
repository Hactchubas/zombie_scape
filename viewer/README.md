# Maze Viewer - Visualization Tool

Simple HTML/JS viewer for visualizing generated mazes without adding rendering code to the library.

## Quick Start

### 1. Generate a maze as JSON

```bash
# Generate a 15x15 maze with seed 12345
cargo run --example export_maze -- --width 15 --height 15 --seed 12345 > maze.json

# Generate a 20x20 maze with random seed
cargo run --example export_maze -- --width 20 --height 20 --random > maze.json

# Generate with default settings (15x15, seed 42)
cargo run --example export_maze > maze.json
```

### 2. Open the viewer

Open `maze_viewer.html` in your web browser (double-click or `open maze_viewer.html`)

### 3. Load your maze

Click "Choose File" and select the `maze.json` file you generated.

## Command Line Options

```bash
cargo run --example export_maze -- [OPTIONS] > output.json

Options:
  --width, -w <N>     Maze width (default: 15)
  --height, -h <N>    Maze height (default: 15)
  --seed, -s <N>      Random seed for reproducible mazes (default: 42)
  --random            Use random seed instead of fixed seed
```

## Viewer Features

- **Show Grid**: Toggle grid cell visualization (walls vs walkable)
- **Show Graph**: Toggle graph edge visualization (connections between nodes)
- **Show Nodes**: Toggle graph node visualization (intersections, dead ends, exits)

## What You'll See

### Grid Layer (Black/White)
- **Black cells**: Walls (impassable)
- **White cells**: Walkable paths

### Graph Layer (Colored dots and lines)
- **Blue lines**: Connections between graph nodes (pathfinding will use these)
- **Red dot**: Exit (goal for fugitive)
- **Yellow dots**: Intersections (3+ connections)
- **Green dots**: Dead ends (1 connection)
- **Gray dots**: Corridors (2 connections)

## Examples

Generate different maze sizes:

```bash
# Small maze for debugging
cargo run --example export_maze -- -w 10 -h 10 -s 999 > small_maze.json

# Large maze for testing performance
cargo run --example export_maze -- -w 50 -h 50 -s 777 > large_maze.json

# Various aspect ratios
cargo run --example export_maze -- -w 30 -h 15 -s 555 > wide_maze.json
cargo run --example export_maze -- -w 15 -h 30 -s 444 > tall_maze.json
```

## JSON Structure

The exported JSON contains:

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
    "width": 15,
    "height": 15,
    "cell_size": 1.0,
    "cells": [["wall", "walkable", ...], ...]
  },
  "graph": {
    "nodes": [
      {"id": 0, "x": 0.5, "y": 0.5, "node_type": "intersection"},
      ...
    ],
    "edges": [
      {"from": 0, "to": 1, "weight": 1.0},
      ...
    ]
  }
}
```

## Troubleshooting

**Maze looks all white/all black**
- The maze might be too small (< 3x3) or generation failed
- Try a larger size: `--width 15 --height 15`

**Graph edges look wrong**
- This is expected! The graph creates nodes for ALL walkable cells, not just intersections
- This gives precise positioning for pathfinding algorithms

**Can't see the maze**
- Make sure the JSON file is valid: `cat maze.json | jq .` (if you have jq installed)
- Check browser console for errors (F12)

## Why Separate Visualization?

Keeping the library pure (no rendering code) means:
- ✅ No graphics dependencies in the simulation
- ✅ Can run on headless servers
- ✅ Easy to integrate with any rendering system (web, Unity, Godot, etc.)
- ✅ JSON output can be used by other tools

## Next Steps

Once you're confident the maze generation works:
1. Implement pathfinding algorithms (A*, Dijkstra)
2. Test pathfinding by exporting paths as JSON
3. Update the viewer to show paths
4. Add agent simulation and export agent positions over time
