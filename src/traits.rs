use crate::{pathfinding::Path, Grid2D, Node, WeightedGraph};
use std::collections::HashMap;
use crate::types::NodeId;

/// Generic Vector trait for N-dimensional vectors
///
/// Provides mathematical operations for vectors of arbitrary dimensions.
/// Currently implemented for Vector2D.
///
/// # Mathematical Operations
/// - Basic: new, get, cardinality
/// - Magnitude: modulus, unit, normalized
/// - Products: dot, cross
/// - Projections: projected_at, decompose
/// - Angles: angle_dot, angle_cross, angle_between, pseudo_angle
pub trait Vector where Self: Sized {
    /// Create a new vector from dimension values
    fn new(dims: Vec<f32>) -> Self;

    /// Get the value at a specific dimension index
    fn get(&self, index: usize) -> Option<f32>;

    /// Return the number of dimensions of a Vector
    fn cardinality(&self) -> usize;

    /// Return if the value of dimension { r } is positive
    fn signal_in_r(&self, r: usize) -> bool;

    /// Return the modulus (magnitude/length) of Self
    fn modulus(&self) -> f32;

    /// Return the unitary vector of Self
    fn unit(&self) -> Self;

    /// Cross product with another vector
    fn cross(&self, other: &Self) -> Self;

    /// Dot product with another vector
    fn dot(&self, other: &Self) -> f32;

    /// Project this vector onto another vector
    fn projected_at(&self, other: &Self) -> Self;

    /// Decompose this vector into parallel and perpendicular components relative to another
    fn decompose(&self, other: &Self) -> (Self, Self);

    /// Linear combination: alpha*self + beta*other
    fn parameterized_reaction(&self, alpha: f32, other: &Self, beta: f32) -> Self;

    /// Return normalized (unit) vector
    fn normalized(&self) -> Self;

    /// Calculate angle using dot product
    fn angle_dot(&self, other: &Self) -> f32;

    /// Calculate angle using cross product
    fn angle_cross(&self, other: &Self) -> f32;

    /// Calculate angle using both dot and cross products
    fn angle_both(&self, other: &Self) -> f32;

    /// Calculate angle between vectors using specified method
    fn angle_between(&self, other: &Self, method: usize) -> f32;

    /// Calculate pseudo-angle (faster than true angle)
    fn pseudo_angle(&self) -> f32;

    /// Calculate pseudo-angle between two vectors in range [0,8)
    fn pseudo_angle_between(&self, other: Self) -> f32;
}

/// Trait for maze generation algorithms
///
/// Defines the interface for different maze generation strategies.
/// Implementations can create various maze types:
/// - **Perfect Mazes**: Tree structure with exactly one path between any two points (no loops)
/// - **Braided/Imperfect Mazes**: Contains loops and cycles, multiple paths between points
///
/// # Common Pattern
/// Generators typically:
/// 1. Generate grid structure with walls and walkable cells
/// 2. Find start and exit positions
/// 3. Convert grid to graph topology (nodes at decision points and turns)
///
/// # Helper Methods
/// The trait provides default implementations for common operations:
/// - `find_furthest_cell`: BFS to find exit location
/// - `grid_to_graph`: Convert grid to sparse graph representation
/// - `is_turn`: Detect direction changes in corridors
/// - `trace_corridor`: Follow corridors between decision points
pub trait MazeGenerator {
    /// Generate a maze and return both grid and graph representations
    ///
    /// # Returns
    /// (Grid2D, WeightedGraph) - Grid for collision detection, graph for pathfinding
    fn generate(&mut self) -> (Grid2D, WeightedGraph);

    /// Find the furthest walkable cell from start using BFS
    ///
    /// Used to place the exit at the most distant location from start.
    ///
    /// # Arguments
    /// * `grid` - The maze grid
    /// * `start` - Starting position (grid coordinates)
    ///
    /// # Returns
    /// Grid coordinates of the furthest reachable cell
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
                if !visited[ny][nx] && grid.get_cell(nx, ny) == Some(crate::CellType::Walkable) {
                    visited[ny][nx] = true;
                    queue.push_back((nx, ny));
                }
            }
        }

        furthest
    }

    /// Check if a cell with 2 neighbors is a straight corridor or a turn
    ///
    /// # Arguments
    /// * `x`, `y` - Cell grid coordinates
    /// * `neighbors` - List of walkable neighbor coordinates
    ///
    /// # Returns
    /// `true` if this is a turn (direction change), `false` if straight corridor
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

    /// Trace a corridor from start position until hitting a graph node
    ///
    /// Follows a corridor cell-by-cell until reaching a decision point
    /// (intersection, dead end, turn, start, or exit).
    ///
    /// # Arguments
    /// * `grid` - The maze grid
    /// * `pos` - Starting position in corridor
    /// * `came_from` - Previous position (to avoid backtracking)
    /// * `node_map` - Map of grid positions to graph node IDs
    ///
    /// # Returns
    /// `Some((target_node_id, distance))` if a node is found, `None` otherwise
    fn trace_corridor(
        &self,
        grid: &Grid2D,
        mut pos: (usize, usize),
        came_from: (usize, usize),
        node_map: &HashMap<(usize, usize), NodeId>,
    ) -> Option<(NodeId, f32)> {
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
                .filter(|&n| n != prev && grid.get_cell(n.0, n.1) == Some(crate::CellType::Walkable))
                .collect();

            match neighbors.len() {
                0 => return None, // Dead end (shouldn't happen)
                1 => {
                    prev = pos;
                    pos = neighbors[0];
                    distance += grid.cell_size();
                }
                _ => return None, // Unexpected branching
            }
        }
    }

    /// Convert grid to medium-density weighted graph
    ///
    /// Creates nodes at decision points (intersections, dead ends, turns, start, exit)
    /// and traces corridors between them to create edges.
    ///
    /// # Arguments
    /// * `grid` - The maze grid
    /// * `start_pos` - Start position (grid coordinates)
    /// * `exit_pos` - Exit position (grid coordinates)
    ///
    /// # Returns
    /// WeightedGraph with nodes at key locations and edges representing corridors
    fn grid_to_graph(
        &self,
        grid: &Grid2D,
        start_pos: (usize, usize),
        exit_pos: (usize, usize),
    ) -> WeightedGraph {
        use crate::types::NodeType;

        let mut graph = WeightedGraph::new();
        let mut node_map: HashMap<(usize, usize), NodeId> = HashMap::new();

        // First pass: Identify nodes (intersections, dead ends, turns, start, exit)
        for y in 0..grid.height() {
            for x in 0..grid.width() {
                if grid.get_cell(x, y) != Some(crate::CellType::Walkable) {
                    continue;
                }

                let neighbors: Vec<_> = grid
                    .get_neighbors_4(x, y)
                    .into_iter()
                    .filter(|(nx, ny)| grid.get_cell(*nx, *ny) == Some(crate::CellType::Walkable))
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
                if grid.get_cell(nx, ny) != Some(crate::CellType::Walkable) {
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
}



pub trait PathFinder {
    fn find_path(&self, graph: &WeightedGraph, start: Node, goal: Node) -> Option<Path>;
}
