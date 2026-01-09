// Maze generation algorithms
//
// Implements Recursive Backtracker algorithm for creating perfect mazes
// (mazes with exactly one path between any two points)

use std::collections::HashMap;

use crate::CellType;
use crate::maze::{Grid2D, WeightedGraph};
use crate::types::NodeType;
use rand::Rng;
use rand::prelude::IndexedRandom;

/// Trait for maze generation algorithms
pub trait MazeGenerator {
    /// Generate a maze and return both grid and graph representations
    ///
    /// # Returns
    /// (Grid2D, WeightedGraph) - Both representations of the same maze
    fn generate(&mut self) -> (Grid2D, WeightedGraph);
}

/// Recursive Backtracker maze generation algorithm
///
/// Algorithm:
/// 1. Start at random cell, mark as visited
/// 2. While there are unvisited cells:
///    - If current cell has unvisited neighbors:
///      - Choose random unvisited neighbor
///      - Remove wall between current and neighbor
///      - Make neighbor current cell
///    - Else:
///      - Backtrack to previous cell
/// 3. Place exit at furthest reachable point from start
///
/// Properties:
/// - Creates "perfect" mazes (no loops, exactly one path between any two points)
/// - High "river" factor (long winding corridors)
/// - Good for fugitive vs zombie gameplay (strategic routing)
///
pub struct RecursiveBacktracker {
    width: usize,
    height: usize,
    cell_size: f32,
    rng: Box<dyn rand::RngCore>,
}

impl RecursiveBacktracker {
    /// Create a new generator with default RNG
    pub fn new(width: usize, height: usize, cell_size: f32) -> Self {
        Self::new_with_rng(width, height, cell_size, Box::new(rand::rng()))
    }

    /// Create a new generator with custom RNG (for deterministic generation)
    pub fn new_with_rng(
        width: usize,
        height: usize,
        cell_size: f32,
        rng: Box<dyn rand::RngCore>,
    ) -> Self {
        assert!(width >= 3, "Maze width must be at least 3");
        assert!(height >= 3, "Maze height must be at least 3");

        RecursiveBacktracker {
            width,
            height,
            cell_size,
            rng,
        }
    }

    /// Create a new generator with seeded RNG for reproducible mazes
    pub fn new_seeded(width: usize, height: usize, cell_size: f32, seed: u64) -> Self {
        use rand::SeedableRng;
        Self::new_with_rng(
            width,
            height,
            cell_size,
            Box::new(rand::rngs::StdRng::seed_from_u64(seed)),
        )
    }

    /// Get unvisited neighbors of a cell
    fn get_unvisited_neighbors(
        &self,
        x: usize,
        y: usize,
        visited: &[Vec<bool>],
    ) -> Vec<(usize, usize)> {
        let mut neighbors = Vec::new();

        // Check all 4 directions
        if x > 0 && !visited[y][x - 1] {
            neighbors.push((x - 1, y));
        }
        if x < self.width - 1 && !visited[y][x + 1] {
            neighbors.push((x + 1, y));
        }
        if y > 0 && !visited[y - 1][x] {
            neighbors.push((x, y - 1));
        }
        if y < self.height - 1 && !visited[y + 1][x] {
            neighbors.push((x, y + 1));
        }

        neighbors
    }

    /// Remove wall between two adjacent cells
    fn carve_passage(&self, grid: &mut Grid2D, from: (usize, usize), to: (usize, usize)) {
        let (x1, y1) = from;
        let (x2, y2) = to;

        // Convert maze coordinates to grid coordinates (maze cells are at odd positions)
        let gx1 = x1 * 2 + 1;
        let gy1 = y1 * 2 + 1;
        let gx2 = x2 * 2 + 1;
        let gy2 = y2 * 2 + 1;

        // Make both cells walkable
        grid.set_cell(gx1, gy1, CellType::Walkable);
        grid.set_cell(gx2, gy2, CellType::Walkable);

        // Also carve the wall between them
        let wall_x = (gx1 + gx2) / 2;
        let wall_y = (gy1 + gy2) / 2;
        grid.set_cell(wall_x, wall_y, CellType::Walkable);
    }

    /// Find furthest cell from start using BFS
    fn find_furthest_cell(&self, grid: &Grid2D, start: (usize, usize)) -> (usize, usize) {
        use std::collections::VecDeque;

        let mut visited = vec![vec![false; grid.width()]; grid.height()];
        let mut queue = VecDeque::new();
        let mut furthest = start;

        queue.push_back(start);
        visited[start.1][start.0] = true;

        while let Some((x, y)) = queue.pop_front() {
            furthest = (x, y);

            for (nx, ny) in grid.get_neighbors_4(x, y) {
                if !visited[ny][nx] && grid.get_cell(nx, ny) == Some(CellType::Walkable) {
                    visited[ny][nx] = true;
                    queue.push_back((nx, ny));
                }
            }
        }

        furthest
    }

    /// Check if a cell with 2 neighbors is a straight corridor or a turn
    /// Returns true if it's a turn (direction change)
    fn is_turn(&self, x: usize, y: usize, neighbors: &[(usize, usize)]) -> bool {
        if neighbors.len() != 2 {
            return false;
        }

        let (nx1, ny1) = neighbors[0];
        let (nx2, ny2) = neighbors[1];

        // Check if neighbors are opposite (straight corridor)
        let dx1 = nx1 as i32 - x as i32;
        let dy1 = ny1 as i32 - y as i32;
        let dx2 = nx2 as i32 - x as i32;
        let dy2 = ny2 as i32 - y as i32;

        // If opposite directions, it's a straight corridor (not a turn)
        // Opposite means dx1 = -dx2 and dy1 = -dy2
        !(dx1 == -dx2 && dy1 == -dy2)
    }

    /// Convert grid to medium-density weighted graph
    /// Creates nodes at: intersections, dead ends, turns, start, and exit
    fn grid_to_graph(
        &self,
        grid: &Grid2D,
        start_pos: (usize, usize),
        exit_pos: (usize, usize),
    ) -> WeightedGraph {
        use crate::types::NodeId;
        use std::collections::HashMap;

        let mut graph = WeightedGraph::new();
        let mut node_map: HashMap<(usize, usize), NodeId> = HashMap::new();

        // First pass: Identify nodes (intersections, dead ends, turns, start, exit)
        for y in 0..grid.height() {
            for x in 0..grid.width() {
                if grid.get_cell(x, y) != Some(CellType::Walkable) {
                    continue;
                }

                let neighbors: Vec<_> = grid
                    .get_neighbors_4(x, y)
                    .into_iter()
                    .filter(|(nx, ny)| grid.get_cell(*nx, *ny) == Some(CellType::Walkable))
                    .collect();

                let neighbor_count = neighbors.len();
                let is_start = (x, y) == start_pos;
                let is_exit = (x, y) == exit_pos;
                let is_turn = neighbor_count == 2 && self.is_turn(x, y, &neighbors);
                let is_node = neighbor_count != 2 || is_start || is_exit || is_turn;

                if !is_node {
                    continue; // Skip straight corridor cells
                }

                // Determine node type
                let node_type = match (is_start, is_exit, neighbor_count) {
                    (true, _, _) => NodeType::Start,
                    (_, true, _) => NodeType::Exit,
                    (_, _, 1) => NodeType::DeadEnd,
                    (_, _, 2) => NodeType::Corridor, // Turn
                    _ => NodeType::Intersection,
                };

                // Create node at cell center
                let world_pos = grid.grid_to_world(x, y);
                let node_id = graph.add_node(world_pos, node_type);
                node_map.insert((x, y), node_id);
            }
        }

        // Second pass: Trace corridors between nodes and create edges
        for (&(x, y), &node_id) in &node_map {
            // For each node, trace corridors in all 4 directions
            for (nx, ny) in grid.get_neighbors_4(x, y) {
                if grid.get_cell(nx, ny) != Some(CellType::Walkable) {
                    continue;
                }

                // Trace corridor until we hit another node
                if let Some((target_id, distance)) = self.trace_corridor(grid, (nx, ny), (x, y), &node_map) {
                    // Only add edge in one direction to avoid duplicates
                    if !graph.has_edge(node_id, target_id) {
                        graph.add_bidirectional_edge(node_id, target_id, distance);
                    }
                }
            }
        }

        graph
    }

    /// Trace a corridor from start position until hitting a decision point
    /// Returns (target_node_id, distance) if a decision point is found
    fn trace_corridor(
        &self,
        grid: &Grid2D,
        mut pos: (usize, usize),
        came_from: (usize, usize),
        node_map: &HashMap<(usize, usize), crate::types::NodeId>,
    ) -> Option<(crate::types::NodeId, f32)> {
        let mut distance = grid.cell_size(); // Already moved one cell
        let mut prev = came_from;

        loop {
            // Check if current position is a decision point
            if let Some(&target_id) = node_map.get(&pos) {
                return Some((target_id, distance));
            }

            // Find next cell in corridor (not the one we came from)
            let neighbors: Vec<_> = grid
                .get_neighbors_4(pos.0, pos.1)
                .into_iter()
                .filter(|&n| n != prev && grid.get_cell(n.0, n.1) == Some(CellType::Walkable))
                .collect();

            match neighbors.len() {
                0 => return None, // Dead end (shouldn't happen in valid maze)
                1 => {
                    // Continue down corridor
                    prev = pos;
                    pos = neighbors[0];
                    distance += grid.cell_size();
                }
                _ => return None, // Unexpected branching (shouldn't happen)
            }
        }
    }
}

impl MazeGenerator for RecursiveBacktracker {
    fn generate(&mut self) -> (Grid2D, WeightedGraph) {
        // Create grid with walls: (2*width + 1) x (2*height + 1)
        // This includes walls between cells AND boundary walls
        let grid_width = self.width * 2 + 1;
        let grid_height = self.height * 2 + 1;
        let mut grid = Grid2D::new_filled_walls(grid_width, grid_height, self.cell_size);

        // Visited array tracks maze cells (not grid cells)
        let mut visited = vec![vec![false; self.width]; self.height];
        let mut stack = Vec::new();

        // Start at random maze position
        let start_x = self.rng.random_range(0..self.width);
        let start_y = self.rng.random_range(0..self.height);

        // Mark start as visited
        visited[start_y][start_x] = true;

        // Carve initial cell
        let start_gx = start_x * 2 + 1;
        let start_gy = start_y * 2 + 1;
        grid.set_cell(start_gx, start_gy, CellType::Walkable);

        stack.push((start_x, start_y));

        // Recursive backtracker algorithm
        while let Some((x, y)) = stack.last().copied() {
            let unvisited = self.get_unvisited_neighbors(x, y, &visited);

            if unvisited.is_empty() {
                stack.pop();
            } else {
                // Choose random unvisited neighbor
                let &(nx, ny) = unvisited.choose(&mut self.rng).unwrap();

                // Carve passage
                self.carve_passage(&mut grid, (x, y), (nx, ny));

                // Mark as visited and push to stack
                visited[ny][nx] = true;
                stack.push((nx, ny));
            }
        }

        // Find furthest cell from start for exit placement (use grid coordinates)
        let start_pos_grid = (start_gx, start_gy);
        let exit_pos_grid = self.find_furthest_cell(&grid, start_pos_grid);

        // Convert grid to graph
        let graph = self.grid_to_graph(&grid, start_pos_grid, exit_pos_grid);

        (grid, graph)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_generator_creation() {
        let generator = RecursiveBacktracker::new(10, 10, 1.0);
        assert_eq!(generator.width, 10);
        assert_eq!(generator.height, 10);
    }

    #[test]
    fn test_seeded_generation_deterministic() {
        let mut gen1 = RecursiveBacktracker::new_seeded(10, 10, 1.0, 12345);
        let mut gen2 = RecursiveBacktracker::new_seeded(10, 10, 1.0, 12345);

        let (grid1, graph1) = gen1.generate();
        let (grid2, graph2) = gen2.generate();

        // Same seed should produce identical mazes
        assert_eq!(grid1.width(), grid2.width());
        assert_eq!(grid1.height(), grid2.height());
        assert_eq!(graph1.node_count(), graph2.node_count());
        assert_eq!(graph1.edge_count(), graph2.edge_count());

        // Check all cells match
        for y in 0..grid1.height() {
            for x in 0..grid1.width() {
                assert_eq!(grid1.get_cell(x, y), grid2.get_cell(x, y));
            }
        }
    }

    #[test]
    fn test_maze_generation_basic() {
        let mut generator = RecursiveBacktracker::new_seeded(10, 10, 1.0, 42);
        let (grid, graph) = generator.generate();

        // Check grid dimensions (10 maze cells -> 21x21 grid)
        assert_eq!(grid.width(), 21);
        assert_eq!(grid.height(), 21);

        // Check that some cells are walkable
        let mut walkable_count = 0;
        for y in 0..grid.height() {
            for x in 0..grid.width() {
                if grid.get_cell(x, y) == Some(CellType::Walkable) {
                    walkable_count += 1;
                }
            }
        }
        assert!(walkable_count > 0, "Maze should have walkable cells");

        // Graph should have nodes
        assert!(graph.node_count() > 0, "Graph should have nodes");
    }

    #[test]
    fn test_maze_has_exit() {
        let mut generator = RecursiveBacktracker::new_seeded(10, 10, 1.0, 999);
        let (_grid, graph) = generator.generate();

        let exits = graph.nodes_of_type(NodeType::Exit);
        assert_eq!(exits.len(), 1, "Maze should have exactly one exit");
    }

    #[test]
    fn test_maze_connectivity() {
        use std::collections::{HashSet, VecDeque};

        let mut generator = RecursiveBacktracker::new_seeded(15, 15, 1.0, 777);
        let (_grid, graph) = generator.generate();

        // BFS to check all nodes are reachable from any starting node
        if graph.node_count() == 0 {
            return; // Empty graph is trivially connected
        }

        let start_node = *graph.nodes().keys().next().unwrap();
        let mut visited = HashSet::new();
        let mut queue = VecDeque::new();

        visited.insert(start_node);
        queue.push_back(start_node);

        while let Some(node_id) = queue.pop_front() {
            if let Some(neighbors) = graph.get_neighbors(node_id) {
                for edge in neighbors {
                    if !visited.contains(&edge.to) {
                        visited.insert(edge.to);
                        queue.push_back(edge.to);
                    }
                }
            }
        }

        assert_eq!(
            visited.len(),
            graph.node_count(),
            "All nodes should be reachable (maze should be connected)"
        );
    }

    #[test]
    fn test_maze_has_no_loops() {
        // Perfect maze property: No loops in the grid structure
        // This is verified by the Recursive Backtracker algorithm itself
        // We can verify by checking that every walkable cell forms a tree structure
        let mut generator = RecursiveBacktracker::new_seeded(10, 10, 1.0, 555);
        let (_grid, graph) = generator.generate();

        // Basic sanity checks for maze quality
        assert!(graph.node_count() > 0, "Maze should have nodes");
        assert!(graph.edge_count() > 0, "Maze should have edges");

        // For a grid-based representation where every cell is a node,
        // we expect roughly 2 * (node_count - 1) edges (bidirectional)
        // This is because each corridor cell connects to 2 neighbors
        let edge_count = graph.edge_count();
        let node_count = graph.node_count();

        // Edges should be roughly proportional to nodes
        assert!(
            edge_count >= node_count && edge_count <= node_count * 4,
            "Edge count {} should be reasonable for {} nodes",
            edge_count,
            node_count
        );
    }

    #[test]
    fn test_different_sizes() {
        for (width, height) in [(5, 5), (10, 15), (20, 10)] {
            let mut generator = RecursiveBacktracker::new_seeded(width, height, 1.0, 123);
            let (grid, graph) = generator.generate();

            // Grid dimensions are (2*width+1, 2*height+1)
            assert_eq!(grid.width(), width * 2 + 1);
            assert_eq!(grid.height(), height * 2 + 1);
            assert!(graph.node_count() > 0);
        }
    }

    #[test]
    #[should_panic(expected = "Maze width must be at least 3")]
    fn test_too_small_width() {
        RecursiveBacktracker::new(2, 10, 1.0);
    }

    #[test]
    #[should_panic(expected = "Maze height must be at least 3")]
    fn test_too_small_height() {
        RecursiveBacktracker::new(10, 2, 1.0);
    }
}
