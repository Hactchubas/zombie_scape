use crate::pathfinding::PathFinder;
use crate::traits::Vector;
use crate::{Grid2D, NodeId, Seek, SteeringBehavior, Vector2D, WeightedGraph};
use rand::Rng;
use serde::{Deserialize, Serialize};

/// Zombie AI states for the Finite State Machine
///
/// The zombie uses a two-state FSM to govern its behavior:
/// - **Wander**: Default exploratory behavior when no fugitive is visible
/// - **Pursuit**: Activated when fugitive enters vision cone, with tracking of last known position
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum ZombieState {
    /// Wandering state: zombie explores randomly by navigating to random graph nodes
    Wander,
    /// Pursuit state: zombie chases fugitive or navigates to last known position
    ///
    /// The zombie uses pathfinding to navigate to the fugitive's current position
    /// or last known position using Dijkstra's algorithm.
    Pursuit {
        /// Last position where the fugitive was seen
        last_seen_position: Option<Vector2D>,
    },
}

/// Zombie agent that pursues the fugitive using a Finite State Machine
///
/// The zombie AI uses a two-state FSM:
/// - **Wander**: Default exploratory behavior using graph-based pathfinding to random nodes
/// - **Pursuit**: Activated when fugitive enters vision cone, uses pathfinding to chase
///
/// # Vision System
///
/// Zombies have a limited field of view defined by:
/// - `vision_range`: Maximum detection distance
/// - `vision_angle`: Half-angle of the vision cone (e.g., π/3 = 60 degrees)
///
/// Vision checks combine three conditions:
/// 1. Distance check: fugitive within `vision_range`
/// 2. Angle check: fugitive within vision cone based on zombie's facing direction
/// 3. Line-of-sight check: no walls blocking the view (using Bresenham ray casting)
///
/// # State Transitions
///
/// ## Wander → Pursuit
/// Triggered when the fugitive enters the zombie's vision cone.
/// Zombie switches from navigating to random nodes to pathfinding toward fugitive.
///
/// ## Pursuit → Pursuit (Lost Target)
/// When the fugitive leaves vision, the zombie remembers the last known position
/// and uses pathfinding to navigate there.
///
/// ## Pursuit (Lost Target) → Wander
/// When the zombie reaches the last known position and doesn't find the fugitive,
/// it returns to wandering (navigating to random nodes).
///
/// # Examples
///
/// ```rust,ignore
/// let zombie = ZombieAgent::new(
///     Vector2D::from_coords(5.0, 5.0),
///     3.5, // max_speed
///     10.0, // vision_range
///     std::f32::consts::PI / 3.0, // vision_angle (60 degrees)
/// );
///
/// // Update loop
/// zombie.update(
///     dt,
///     &grid,
///     &graph,
///     fugitive_pos,
///     fugitive_vel,
/// );
///
/// // Check current state
/// match zombie.state() {
///     ZombieState::Wander => println!("Zombie is wandering"),
///     ZombieState::Pursuit { last_seen_position } => {
///         println!("Zombie is pursuing!");
///     }
/// }
/// ```
#[derive(Debug, Clone)]
pub struct ZombieAgent {
    position: Vector2D,
    velocity: Vector2D,
    max_speed: f32,
    max_force: f32,
    state: ZombieState,
    vision_range: f32,
    vision_angle: f32, // Half-angle in radians
    seek_behavior: Seek,
    wander_target: Option<NodeId>, // Target node for wandering
    current_path: Option<Vec<NodeId>>,
    current_waypoint_index: usize,
    stuck_counter: u32,
    last_position: Vector2D,
}

impl ZombieAgent {
    /// Create a new zombie agent at the given position
    ///
    /// # Arguments
    ///
    /// * `position` - Starting position in world coordinates
    /// * `max_speed` - Maximum movement speed (units per second)
    /// * `vision_range` - Maximum distance for detecting fugitive
    /// * `vision_angle` - Half-angle of vision cone in radians (e.g., π/3 for 60°)
    pub fn new(
        position: Vector2D,
        max_speed: f32,
        vision_range: f32,
        vision_angle: f32,
    ) -> Self {
        ZombieAgent {
            position,
            velocity: Vector2D::from_coords(0.0, 0.0),
            max_speed,
            max_force: max_speed * 2.0,
            state: ZombieState::Wander,
            vision_range,
            vision_angle,
            seek_behavior: Seek::new(),
            wander_target: None,
            current_path: None,
            current_waypoint_index: 0,
            stuck_counter: 0,
            last_position: position,
        }
    }

    /// Update the zombie's state and apply AI behaviors
    ///
    /// This is the main update loop that:
    /// 1. Checks if fugitive is visible
    /// 2. Transitions between states based on visibility
    /// 3. Applies appropriate graph-based pathfinding behavior
    /// 4. Updates physics (velocity and position)
    ///
    /// # Arguments
    ///
    /// * `dt` - Time delta since last update (typically 0.016 for 60 FPS)
    /// * `grid` - Grid representation of the maze (for collision/LOS checks)
    /// * `graph` - Graph representation of the maze (for pathfinding)
    /// * `fugitive_pos` - Current position of the fugitive
    /// * `fugitive_vel` - Current velocity of the fugitive (unused in graph-based navigation)
    pub fn update(
        &mut self,
        dt: f32,
        grid: &Grid2D,
        graph: &WeightedGraph,
        fugitive_pos: Vector2D,
        _fugitive_vel: Vector2D,
    ) {
        // Check if agent is stuck (not moving)
        let movement = (self.position - self.last_position).length();
        if movement < 0.01 {
            self.stuck_counter += 1;
        } else {
            self.stuck_counter = 0;
        }
        self.last_position = self.position;

        // Check visibility of fugitive
        let fugitive_visible = self.is_fugitive_visible(fugitive_pos, grid);

        // State machine: determine steering force based on current state
        let steering_force = match self.state {
            ZombieState::Wander => {
                // Check for transition to Pursuit
                if fugitive_visible {
                    self.state = ZombieState::Pursuit {
                        last_seen_position: Some(fugitive_pos),
                    };
                    self.current_path = None; // Clear any existing path
                    self.wander_target = None; // Clear wander target
                }

                // Execute graph-based wandering
                self.wander_to_random_node(graph)
            }

            ZombieState::Pursuit { last_seen_position } => {
                if fugitive_visible {
                    // Fugitive is visible: update last known position and navigate to fugitive
                    self.state = ZombieState::Pursuit {
                        last_seen_position: Some(fugitive_pos),
                    };
                    self.wander_target = None; // Clear wander target

                    // Navigate directly to fugitive's current position
                    self.navigate_to_position(fugitive_pos, graph)
                } else if let Some(target_pos) = last_seen_position {
                    // Lost sight: navigate to last known position
                    self.navigate_to_position(target_pos, graph)
                } else {
                    // No last known position: transition back to Wander
                    self.state = ZombieState::Wander;
                    self.current_path = None;
                    self.wander_to_random_node(graph)
                }
            }
        };

        // Apply physics (Euler integration)
        self.velocity = (self.velocity + steering_force * dt).truncate(self.max_speed);

        // Calculate new position
        let new_position = self.position + self.velocity * dt;

        // Update position (graph-based movement stays on valid paths)
        self.position = new_position;

        // Replan if stuck for too long
        if self.stuck_counter > 50 {
            self.current_path = None;
            self.wander_target = None;
            self.stuck_counter = 0;
        }
    }

    /// Check if the fugitive is visible within the zombie's vision cone
    ///
    /// Performs a three-part check:
    /// 1. **Range check**: Is fugitive within `vision_range`?
    /// 2. **Angle check**: Is fugitive within the vision cone angle?
    /// 3. **Line-of-sight check**: Are there walls blocking the view?
    ///
    /// # Arguments
    ///
    /// * `fugitive_pos` - Position of the fugitive to check
    /// * `grid` - Grid representation for line-of-sight raycasting
    ///
    /// # Returns
    ///
    /// `true` if fugitive passes all three visibility checks, `false` otherwise
    fn is_fugitive_visible(&self, fugitive_pos: Vector2D, grid: &Grid2D) -> bool {
        // 1. Range check
        let to_fugitive = fugitive_pos - self.position;
        let distance = to_fugitive.length();
        if distance > self.vision_range {
            return false;
        }

        // 2. Angle check (within cone)
        // Facing direction is based on velocity (zombies face where they move)
        let facing = if self.velocity.length() > 0.01 {
            self.velocity.normalized()
        } else {
            // Default facing direction if stationary (facing right)
            Vector2D::from_coords(1.0, 0.0)
        };

        let to_target = to_fugitive.normalized();
        let angle = facing.angle_between(&to_target, 1); // Use dot product method

        // Convert vision_angle from radians to degrees for comparison
        let vision_angle_degrees = self.vision_angle.to_degrees();
        if angle.abs() > vision_angle_degrees {
            return false;
        }

        // 3. Line-of-sight check (no walls blocking)
        self.has_line_of_sight(fugitive_pos, grid)
    }

    /// Check if there's an unobstructed line of sight to the target position
    ///
    /// Uses Bresenham's line algorithm to trace a ray from the zombie to the target.
    /// Returns `false` if any wall cell is encountered along the ray.
    ///
    /// # Arguments
    ///
    /// * `target_pos` - Target position to check line of sight to
    /// * `grid` - Grid representation for checking wall cells
    ///
    /// # Returns
    ///
    /// `true` if path is clear, `false` if walls block the view
    fn has_line_of_sight(&self, target_pos: Vector2D, grid: &Grid2D) -> bool {
        // Convert world positions to grid coordinates
        let start_cell = match grid.world_to_grid(self.position) {
            Some((x, y)) => (x as i32, y as i32),
            None => return false, // Out of bounds
        };

        let end_cell = match grid.world_to_grid(target_pos) {
            Some((x, y)) => (x as i32, y as i32),
            None => return false, // Out of bounds
        };

        // Get all cells along the line using Bresenham's algorithm
        let cells = Self::trace_line(start_cell, end_cell);

        // Check if any cell is a wall
        for (x, y) in cells {
            if x >= 0 && y >= 0 {
                let world_pos = grid.grid_to_world(x as usize, y as usize);
                if grid.is_wall(world_pos) {
                    return false;
                }
            }
        }

        true
    }

    /// Trace a line between two grid cells using Bresenham's algorithm
    ///
    /// Returns all grid cells that the line passes through.
    ///
    /// # Arguments
    ///
    /// * `start` - Starting cell (x, y)
    /// * `end` - Ending cell (x, y)
    ///
    /// # Returns
    ///
    /// Vector of (x, y) cell coordinates along the line
    fn trace_line(start: (i32, i32), end: (i32, i32)) -> Vec<(i32, i32)> {
        let mut cells = Vec::new();
        let (mut x0, mut y0) = start;
        let (x1, y1) = end;

        let dx = (x1 - x0).abs();
        let dy = (y1 - y0).abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx - dy;

        loop {
            cells.push((x0, y0));

            if x0 == x1 && y0 == y1 {
                break;
            }

            let e2 = 2 * err;
            if e2 > -dy {
                err -= dy;
                x0 += sx;
            }
            if e2 < dx {
                err += dx;
                y0 += sy;
            }
        }

        cells
    }

    /// Wander to a random node on the graph
    ///
    /// This method implements graph-based wandering behavior:
    /// 1. If no wander target exists, pick a random node
    /// 2. Navigate to that node using pathfinding
    /// 3. When reached, pick a new random node
    ///
    /// # Arguments
    ///
    /// * `graph` - Graph representation for pathfinding
    ///
    /// # Returns
    ///
    /// Steering force vector to apply this frame
    fn wander_to_random_node(&mut self, graph: &WeightedGraph) -> Vector2D {
        // Check if we need a new wander target
        if self.wander_target.is_none() {
            self.wander_target = self.pick_random_node(graph);
            self.current_path = None; // Force replanning
        }

        // Check if we've reached the wander target
        if let Some(target_node) = self.wander_target {
            if let Some(target_pos) = graph.nodes().get(&target_node).map(|n| n.position()) {
                let distance_to_target = (self.position - target_pos).length();
                if distance_to_target < 1.0 {
                    // Reached target, pick a new one
                    self.wander_target = self.pick_random_node(graph);
                    self.current_path = None;
                }
            }
        }

        // Navigate to the wander target
        if let Some(target_node) = self.wander_target {
            self.navigate_to_node(target_node, graph)
        } else {
            // No valid target - return zero force
            Vector2D::from_coords(0.0, 0.0)
        }
    }

    /// Navigate to a specific position on the graph using pathfinding
    ///
    /// This method:
    /// 1. Finds the nearest node to the target position
    /// 2. Plans a path using Dijkstra
    /// 3. Follows the path using Seek steering behavior
    /// 4. Transitions back to Wander when reaching the destination (for Pursuit state)
    ///
    /// # Arguments
    ///
    /// * `target_pos` - Target position in world coordinates
    /// * `graph` - Graph representation for pathfinding
    ///
    /// # Returns
    ///
    /// Steering force vector to apply this frame
    fn navigate_to_position(&mut self, target_pos: Vector2D, graph: &WeightedGraph) -> Vector2D {
        // Check if we've reached the target position
        let distance_to_target = (self.position - target_pos).length();
        if distance_to_target < 1.0 {
            // Reached target, transition back to Wander if in Pursuit state
            if matches!(self.state, ZombieState::Pursuit { .. }) {
                self.state = ZombieState::Wander;
                self.current_path = None;
            }
            return Vector2D::from_coords(0.0, 0.0);
        }

        // Find the closest node to the target position
        if let Some((goal_node, _)) = graph.node_at_position(target_pos) {
            self.navigate_to_node(goal_node, graph)
        } else {
            // Target position not on graph - return zero force
            Vector2D::from_coords(0.0, 0.0)
        }
    }

    /// Navigate to a specific node on the graph
    ///
    /// Plans a path using Dijkstra and follows it with Seek steering.
    ///
    /// # Arguments
    ///
    /// * `goal_node` - Target node ID
    /// * `graph` - Graph representation for pathfinding
    ///
    /// # Returns
    ///
    /// Steering force vector to apply this frame
    fn navigate_to_node(&mut self, goal_node: NodeId, graph: &WeightedGraph) -> Vector2D {
        // Plan or replan path if needed
        if self.current_path.is_none() {
            self.plan_path(goal_node, graph);
        }

        // Follow the path using Seek steering
        if let Some(waypoint_pos) = self.get_next_waypoint(graph) {
            let force = self.seek_behavior.calculate(
                self.position,
                self.velocity,
                self.max_speed,
                self.max_force,
                waypoint_pos,
            );

            // Check if reached current waypoint
            if (self.position - waypoint_pos).length() < 1.0 {
                self.advance_waypoint();
            }

            force
        } else {
            // No valid path - return zero force
            Vector2D::from_coords(0.0, 0.0)
        }
    }

    /// Pick a random node from the graph for wandering
    ///
    /// # Arguments
    ///
    /// * `graph` - Graph representation
    ///
    /// # Returns
    ///
    /// Random node ID, or None if graph is empty
    fn pick_random_node(&self, graph: &WeightedGraph) -> Option<NodeId> {
        let nodes: Vec<NodeId> = graph.nodes().keys().copied().collect();
        if nodes.is_empty() {
            return None;
        }

        let mut rng = rand::rng();
        let index = rng.random_range(0..nodes.len());
        Some(nodes[index])
    }

    /// Plan a path to the target node using Dijkstra's algorithm
    ///
    /// Finds the nearest graph node to the current position,
    /// then computes the shortest path using Dijkstra. Stores the path in
    /// `current_path` for waypoint following.
    ///
    /// # Arguments
    ///
    /// * `goal_node` - Destination node ID
    /// * `graph` - Graph representation for pathfinding
    fn plan_path(&mut self, goal_node: NodeId, graph: &WeightedGraph) {
        // Find closest node to current position
        if let Some((start_node, _)) = graph.node_at_position(self.position) {
            let pathfinder = PathFinder::new(graph);
            if let Some(path) = pathfinder.dijkstra(start_node, goal_node) {
                self.current_path = Some(path.nodes);
                self.current_waypoint_index = 0;
            }
        }
    }

    /// Get the position of the next waypoint along the current path
    ///
    /// # Arguments
    ///
    /// * `graph` - Graph representation to look up node positions
    ///
    /// # Returns
    ///
    /// `Some(position)` if there's a valid next waypoint, `None` if path is complete or invalid
    fn get_next_waypoint(&self, graph: &WeightedGraph) -> Option<Vector2D> {
        if let Some(ref path) = self.current_path {
            if self.current_waypoint_index < path.len() {
                let node_id = path[self.current_waypoint_index];
                return graph.nodes().get(&node_id).map(|node| node.position());
            }
        }
        None
    }

    /// Advance to the next waypoint in the path
    fn advance_waypoint(&mut self) {
        self.current_waypoint_index += 1;
    }

    /// Get the current position of the zombie
    pub fn position(&self) -> Vector2D {
        self.position
    }

    /// Get the current velocity of the zombie
    pub fn velocity(&self) -> Vector2D {
        self.velocity
    }

    /// Get the current state of the zombie's FSM
    pub fn state(&self) -> ZombieState {
        self.state
    }

    /// Get the zombie's vision range
    pub fn vision_range(&self) -> f32 {
        self.vision_range
    }

    /// Get the zombie's vision angle (half-angle in radians)
    pub fn vision_angle(&self) -> f32 {
        self.vision_angle
    }

    /// Get the current path being followed (if any)
    pub fn current_path(&self) -> Option<&Vec<NodeId>> {
        self.current_path.as_ref()
    }
}

/// Serializable snapshot of zombie state for network transmission
///
/// Includes all information needed for visualization:
/// - Position and velocity for rendering
/// - FSM state for debugging
/// - Vision parameters for rendering vision cone
/// - Last seen position for debugging markers
/// - Current path for rendering pathfinding visualization
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ZombieSnapshot {
    pub position: [f32; 2],
    pub velocity: [f32; 2],
    pub state: String,
    pub vision_range: f32,
    pub vision_angle: f32,
    pub last_seen_position: Option<[f32; 2]>,
    pub current_path: Option<Vec<[f32; 2]>>,
}

impl ZombieSnapshot {
    /// Create a snapshot from a ZombieAgent and graph context
    ///
    /// # Arguments
    ///
    /// * `agent` - The zombie agent to snapshot
    /// * `graph` - Graph representation to resolve path node positions
    pub fn from_agent(agent: &ZombieAgent, graph: &WeightedGraph) -> Self {
        let (state_name, last_seen) = match agent.state {
            ZombieState::Wander => ("wander".to_string(), None),
            ZombieState::Pursuit { last_seen_position } => (
                "pursuit".to_string(),
                last_seen_position.map(|pos| [pos.x(), pos.y()]),
            ),
        };

        let path = agent.current_path.as_ref().map(|path_nodes| {
            path_nodes
                .iter()
                .filter_map(|node_id| graph.nodes().get(node_id))
                .map(|node| [node.position().x(), node.position().y()])
                .collect()
        });

        ZombieSnapshot {
            position: [agent.position.x(), agent.position.y()],
            velocity: [agent.velocity.x(), agent.velocity.y()],
            state: state_name,
            vision_range: agent.vision_range,
            vision_angle: agent.vision_angle,
            last_seen_position: last_seen,
            current_path: path,
        }
    }
}

// Keep the old From implementation for backwards compatibility,
// but note it won't include path information without graph access
impl From<&ZombieAgent> for ZombieSnapshot {
    fn from(agent: &ZombieAgent) -> Self {
        let (state_name, last_seen) = match agent.state {
            ZombieState::Wander => ("wander".to_string(), None),
            ZombieState::Pursuit { last_seen_position } => (
                "pursuit".to_string(),
                last_seen_position.map(|pos| [pos.x(), pos.y()]),
            ),
        };

        ZombieSnapshot {
            position: [agent.position.x(), agent.position.y()],
            velocity: [agent.velocity.x(), agent.velocity.y()],
            state: state_name,
            vision_range: agent.vision_range,
            vision_angle: agent.vision_angle,
            last_seen_position: last_seen,
            current_path: None, // Can't populate without graph access
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_initial_state_is_wander() {
        let zombie = ZombieAgent::new(
            Vector2D::from_coords(5.0, 5.0),
            3.5,
            10.0,
            std::f32::consts::PI / 3.0,
        );
        assert_eq!(zombie.state, ZombieState::Wander);
    }

    #[test]
    fn test_vision_cone_range() {
        use crate::maze::grid::CellType;

        let zombie = ZombieAgent::new(
            Vector2D::from_coords(0.0, 0.0),
            3.5,
            10.0,
            std::f32::consts::PI / 3.0,
        );

        // Create a simple 20x20 grid (all walkable for LOS test)
        let grid = Grid2D::new(20, 20, 1.0, CellType::Walkable);

        // Test in-range position (distance 5.0 < 10.0 vision_range)
        let close_pos = Vector2D::from_coords(5.0, 0.0);
        // Zombie is stationary (velocity = 0), so it faces right by default
        // Target is directly ahead, so angle check should pass
        assert!(zombie.is_fugitive_visible(close_pos, &grid));

        // Test out-of-range position (distance 15.0 > 10.0 vision_range)
        let far_pos = Vector2D::from_coords(15.0, 0.0);
        assert!(!zombie.is_fugitive_visible(far_pos, &grid));
    }

    #[test]
    fn test_vision_cone_angle() {
        use crate::maze::grid::CellType;

        let mut zombie = ZombieAgent::new(
            Vector2D::from_coords(0.0, 0.0),
            3.5,
            10.0,
            std::f32::consts::PI / 3.0, // 60 degrees
        );
        // Set zombie facing right (velocity defines facing direction)
        zombie.velocity = Vector2D::from_coords(1.0, 0.0);

        let grid = Grid2D::new(20, 20, 1.0, CellType::Walkable);

        // Target directly ahead (should be visible)
        let ahead = Vector2D::from_coords(5.0, 0.0);
        assert!(zombie.is_fugitive_visible(ahead, &grid));

        // Target behind (should not be visible)
        let behind = Vector2D::from_coords(-5.0, 0.0);
        assert!(!zombie.is_fugitive_visible(behind, &grid));

        // Target at 90 degrees (perpendicular, outside 60-degree cone)
        let side = Vector2D::from_coords(0.0, 5.0);
        assert!(!zombie.is_fugitive_visible(side, &grid));
    }

    #[test]
    fn test_bresenham_line_tracing() {
        let start = (0, 0);
        let end = (3, 3);
        let cells = ZombieAgent::trace_line(start, end);

        // Should trace diagonal line
        assert!(cells.contains(&(0, 0)));
        assert!(cells.contains(&(1, 1)));
        assert!(cells.contains(&(2, 2)));
        assert!(cells.contains(&(3, 3)));
    }

    #[test]
    fn test_zombie_snapshot_state_names() {
        let zombie_wander = ZombieAgent::new(
            Vector2D::from_coords(5.0, 5.0),
            3.5,
            10.0,
            std::f32::consts::PI / 3.0,
        );
        let snapshot = ZombieSnapshot::from(&zombie_wander);
        assert_eq!(snapshot.state, "wander");

        let mut zombie_pursuit = ZombieAgent::new(
            Vector2D::from_coords(5.0, 5.0),
            3.5,
            10.0,
            std::f32::consts::PI / 3.0,
        );
        zombie_pursuit.state = ZombieState::Pursuit {
            last_seen_position: Some(Vector2D::from_coords(10.0, 10.0)),
        };
        let snapshot = ZombieSnapshot::from(&zombie_pursuit);
        assert_eq!(snapshot.state, "pursuit");
        assert!(snapshot.last_seen_position.is_some());
    }
}
