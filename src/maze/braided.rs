use std::collections::HashMap;

use rand::{seq::IndexedRandom, Rng, SeedableRng};

use crate::{CellType, Grid2D, MazeGenerator, NodeType, RecursiveBacktracker, WeightedGraph};

/// Braided Maze Generator for **Imperfect Mazes**
///
/// Generates mazes with loops and multiple paths between points.
/// Creates a more open maze with additional connections and intersections.
///
/// Algorithm:
/// 1. Generate perfect maze using Recursive Backtracker
/// 2. Identify potential walls that can be removed (walls between walkable cells)
/// 3. Randomly remove walls based on loop_probability to create cycles
/// 4. Rebuild graph to reflect new connections
///
/// Properties:
/// - Multiple paths between any two points
/// - More strategic gameplay (multiple escape routes)
/// - Configurable loop density via loop_probability
pub struct BraidedMazeGenerator {
    width: usize,
    height: usize,
    cell_size: f32,
    loop_probability: f32,  // 0.0 = perfect maze, 1.0 = maximum loops
    rng: Box<dyn rand::RngCore>,
}

impl BraidedMazeGenerator {
    /// Create a new braided maze generator with default RNG
    ///
    /// # Arguments
    /// * `width` - Number of maze cells horizontally
    /// * `height` - Number of maze cells vertically
    /// * `cell_size` - Size of each cell in world units
    /// * `loop_probability` - Percentage of walls to remove (0.0 to 1.0)
    pub fn new(width: usize, height: usize, cell_size: f32, loop_probability: f32) -> Self {
        Self::new_with_rng(width, height, cell_size, loop_probability, Box::new(rand::rng()))
    }

    /// Create a new braided maze generator with custom RNG
    pub fn new_with_rng(
        width: usize,
        height: usize,
        cell_size: f32,
        loop_probability: f32,
        rng: Box<dyn rand::RngCore>,
    ) -> Self {
        assert!(width >= 3, "Maze width must be at least 3");
        assert!(height >= 3, "Maze height must be at least 3");
        assert!((0.0..=1.0).contains(&loop_probability),
                "Loop probability must be between 0.0 and 1.0");

        BraidedMazeGenerator {
            width,
            height,
            cell_size,
            loop_probability,
            rng,
        }
    }

    /// Create a new braided maze generator with seeded RNG
    pub fn new_seeded(
        width: usize,
        height: usize,
        cell_size: f32,
        loop_probability: f32,
        seed: u64,
    ) -> Self {
        use rand::SeedableRng;
        Self::new_with_rng(
            width,
            height,
            cell_size,
            loop_probability,
            Box::new(rand::rngs::StdRng::seed_from_u64(seed)),
        )
    }

    /// Find all removable walls (walls between two walkable cells)
    fn find_removable_walls(&self, grid: &Grid2D) -> Vec<(usize, usize)> {
        let mut walls = Vec::new();

        for y in 1..grid.height() - 1 {
            for x in 1..grid.width() - 1 {
                // Check if this cell is a wall
                if grid.get_cell(x, y) != Some(CellType::Wall) {
                    continue;
                }

                // Check if wall is between two walkable cells (horizontal or vertical)
                let is_horizontal_wall =
                    x > 0 && x < grid.width() - 1 &&
                    grid.get_cell(x - 1, y) == Some(CellType::Walkable) &&
                    grid.get_cell(x + 1, y) == Some(CellType::Walkable);

                let is_vertical_wall =
                    y > 0 && y < grid.height() - 1 &&
                    grid.get_cell(x, y - 1) == Some(CellType::Walkable) &&
                    grid.get_cell(x, y + 1) == Some(CellType::Walkable);

                if is_horizontal_wall || is_vertical_wall {
                    walls.push((x, y));
                }
            }
        }

        walls
    }
}

impl MazeGenerator for BraidedMazeGenerator {
    fn generate(&mut self) -> (Grid2D, WeightedGraph) {
        // Step 1: Generate perfect maze first using Recursive Backtracker
        // Create a new RNG with seed from current RNG
        let seed = self.rng.random();
        let mut perfect_gen = RecursiveBacktracker::new_with_rng(
            self.width,
            self.height,
            self.cell_size,
            Box::new(rand::rngs::StdRng::seed_from_u64(seed)),
        );
        let (mut grid, _) = perfect_gen.generate();

        // Step 2: Find all removable walls
        let removable_walls = self.find_removable_walls(&grid);

        // Step 3: Randomly remove walls to create loops
        let num_to_remove = (removable_walls.len() as f32 * self.loop_probability) as usize;
        let walls_to_remove: Vec<_> = removable_walls
            .choose_multiple(&mut self.rng, num_to_remove)
            .copied()
            .collect();

        for (x, y) in walls_to_remove {
            grid.set_cell(x, y, CellType::Walkable);
        }

        // Step 4: Find start and exit positions
        // Use the same logic as RecursiveBacktracker
        let start_gx = 1; // First maze cell
        let start_gy = 1;
        let start_pos_grid = (start_gx, start_gy);

        // Find furthest cell using BFS
        let exit_pos_grid = self.find_furthest_cell(&grid, start_pos_grid);

        // Step 5: Rebuild graph from modified grid
        let graph = self.grid_to_graph(&grid, start_pos_grid, exit_pos_grid);

        (grid, graph)
    }
}

// Share helper methods between generators
impl BraidedMazeGenerator {
    /// Find furthest cell from start using BFS (copied from RecursiveBacktracker)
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

    /// Convert grid to graph (copied from RecursiveBacktracker)
    fn grid_to_graph(
        &self,
        grid: &Grid2D,
        start_pos: (usize, usize),
        exit_pos: (usize, usize),
    ) -> WeightedGraph {
        use crate::types::NodeId;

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

    /// Check if a cell with 2 neighbors is a straight corridor or a turn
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
        !(dx1 == -dx2 && dy1 == -dy2)
    }

    /// Trace a corridor from start position until hitting a node
    fn trace_corridor(
        &self,
        grid: &Grid2D,
        mut pos: (usize, usize),
        came_from: (usize, usize),
        node_map: &HashMap<(usize, usize), crate::types::NodeId>,
    ) -> Option<(crate::types::NodeId, f32)> {
        let mut distance = grid.cell_size();
        let mut prev = came_from;

        loop {
            // Check if current position is a node
            if let Some(&target_id) = node_map.get(&pos) {
                return Some((target_id, distance));
            }

            // Find next cell in corridor
            let neighbors: Vec<_> = grid
                .get_neighbors_4(pos.0, pos.1)
                .into_iter()
                .filter(|&n| n != prev && grid.get_cell(n.0, n.1) == Some(CellType::Walkable))
                .collect();

            match neighbors.len() {
                0 => return None,
                1 => {
                    prev = pos;
                    pos = neighbors[0];
                    distance += grid.cell_size();
                }
                _ => return None,
            }
        }
    }
}
