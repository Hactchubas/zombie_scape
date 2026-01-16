use crate::ic::{State, StateMachine};
use crate::pathfinding::PathFinder;
use crate::traits::Vector;
use crate::{Grid2D, NodeId, Pursuit, Seek, SteeringBehavior, Vector2D, WeightedGraph};
use rand::Rng;
use serde::{Deserialize, Serialize};

/// Context for zombie FSM states
///
/// Contains all the data that zombie states need to read and modify.
/// This is separated from external environment data (grid, graph, fugitive)
/// which are passed through helper methods.
#[derive(Debug, Clone)]
pub struct ZombieContext {
    /// Current position in world coordinates
    pub position: Vector2D,
    /// Current velocity vector
    pub velocity: Vector2D,
    /// Maximum movement speed
    pub max_speed: f32,
    /// Maximum steering force
    pub max_force: f32,
    /// Vision range for detecting fugitive
    pub vision_range: f32,
    /// Vision cone half-angle in radians
    pub vision_angle: f32,
    /// Current target node for wandering (if any)
    pub wander_target: Option<NodeId>,
    /// Current planned path
    pub current_path: Option<Vec<NodeId>>,
    /// Index of current waypoint in path
    pub current_waypoint_index: usize,
    /// Counter for stuck detection
    pub stuck_counter: u32,
    /// Last position (for stuck detection)
    pub last_position: Vector2D,
    /// Last known position of fugitive (for pursuit)
    pub last_seen_fugitive_position: Option<Vector2D>,
    /// Frames since lost sight of fugitive (for persistence)
    pub frames_since_lost_sight: u32,
}

/// Wander state: zombie explores randomly
///
/// In this state, the zombie navigates to random nodes on the graph.
/// Transitions to Pursuit when the fugitive enters the vision cone.
#[derive(Debug)]
pub struct WanderState;

impl State<ZombieContext> for WanderState {
    fn enter(&mut self, _context: &mut ZombieContext) {
        // Clear pursuit-related data when entering wander
        // wander_target will be set in first update if needed
    }

    fn update(&mut self, _context: &mut ZombieContext) -> Option<Box<dyn State<ZombieContext>>> {
        // Transition logic is handled externally in ZombieAgent::update
        // since it requires checking visibility against grid/graph/fugitive
        // The agent will call transition_to when needed
        None
    }

    fn exit(&mut self, context: &mut ZombieContext) {
        // Clear wander target when leaving wander state
        context.wander_target = None;
    }

    fn name(&self) -> &str {
        "wander"
    }
}

/// Pursuit state: zombie chases the fugitive
///
/// In this state, the zombie actively pursues the fugitive.
/// If the fugitive is visible, paths directly to them.
/// If line of sight is lost, navigates to last known position.
/// Transitions back to Wander when reaching last known position without finding fugitive.
#[derive(Debug)]
pub struct PursuitState;

impl State<ZombieContext> for PursuitState {
    fn enter(&mut self, _context: &mut ZombieContext) {
        // Last seen position should already be set by transition logic
    }

    fn update(&mut self, _context: &mut ZombieContext) -> Option<Box<dyn State<ZombieContext>>> {
        // Transition logic handled externally
        None
    }

    fn exit(&mut self, context: &mut ZombieContext) {
        // Clear last seen position when exiting pursuit
        context.last_seen_fugitive_position = None;
    }

    fn name(&self) -> &str {
        "pursuit"
    }
}

/// Zombie agent that pursues the fugitive using a Finite State Machine
///
/// The zombie AI uses a two-state FSM implemented with the State Pattern:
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
///
/// ## Pursuit → Pursuit (Lost Target)
/// When the fugitive leaves vision, the zombie remembers the last known position
/// and uses pathfinding to navigate there.
///
/// ## Pursuit (Lost Target) → Wander
/// When the zombie reaches the last known position and doesn't find the fugitive,
/// it returns to wandering.
#[derive(Debug)]
pub struct ZombieAgent {
    context: ZombieContext,
    fsm: StateMachine<ZombieContext>,
    seek_behavior: Seek,
    pursuit_behavior: Pursuit,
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
        let context = ZombieContext {
            position,
            velocity: Vector2D::from_coords(0.0, 0.0),
            max_speed,
            max_force: max_speed * 2.0,
            vision_range,
            vision_angle,
            wander_target: None,
            current_path: None,
            current_waypoint_index: 0,
            stuck_counter: 0,
            last_position: position,
            last_seen_fugitive_position: None,
            frames_since_lost_sight: 0,
        };

        let fsm = StateMachine::new(Box::new(WanderState));

        ZombieAgent {
            context,
            fsm,
            seek_behavior: Seek::new(),
            pursuit_behavior: Pursuit::with_look_ahead(1.5), // Predict 1.5 time steps ahead
        }
    }

    /// Update the zombie's state and apply AI behaviors
    ///
    /// This is the main update loop that:
    /// 1. Checks if fugitive is visible
    /// 2. Transitions between states based on visibility
    /// 3. Applies appropriate graph-based pathfinding behavior
    /// 4. Updates physics (velocity and position)
    pub fn update(
        &mut self,
        dt: f32,
        grid: &Grid2D,
        graph: &WeightedGraph,
        fugitive_pos: Vector2D,
        fugitive_vel: Vector2D,
    ) {
        // Check if agent is stuck (not moving)
        let movement = (self.context.position - self.context.last_position).length();
        if movement < 0.01 {
            self.context.stuck_counter += 1;
        } else {
            self.context.stuck_counter = 0;
        }
        self.context.last_position = self.context.position;

        // Check visibility of fugitive
        let fugitive_visible = self.is_fugitive_visible(fugitive_pos, grid);

        // Handle state transitions based on current state and visibility
        let current_state_name = self.fsm.current_state_name();
        match current_state_name {
            "wander" => {
                if fugitive_visible {
                    // Transition to Pursuit
                    self.context.last_seen_fugitive_position = Some(fugitive_pos);
                    self.context.frames_since_lost_sight = 0;
                    self.context.current_path = None;
                    self.fsm
                        .transition_to(Box::new(PursuitState), &mut self.context);
                }
            }
            "pursuit" => {
                if fugitive_visible {
                    // Update last seen position and reset lost sight counter
                    self.context.last_seen_fugitive_position = Some(fugitive_pos);
                    self.context.frames_since_lost_sight = 0;
                } else {
                    // Lost sight - increment counter
                    self.context.frames_since_lost_sight += 1;

                    // Only give up after being unable to find fugitive for a while
                    // Check if we've been searching for too long (300 frames = ~5 seconds at 60 FPS)
                    if self.context.frames_since_lost_sight > 300 {
                        // Give up and return to wander
                        self.context.current_path = None;
                        self.context.frames_since_lost_sight = 0;
                        self.fsm
                            .transition_to(Box::new(WanderState), &mut self.context);
                    } else if let Some(last_pos) = self.context.last_seen_fugitive_position {
                        // Check if we reached last known position
                        let distance_to_last = (self.context.position - last_pos).length();
                        if distance_to_last < 2.0 && self.context.frames_since_lost_sight > 60 {
                            // At last position and fugitive not there after 1 second - give up sooner
                            self.context.current_path = None;
                            self.context.frames_since_lost_sight = 0;
                            self.fsm
                                .transition_to(Box::new(WanderState), &mut self.context);
                        }
                    }
                }
            }
            _ => {}
        }

        // Execute behavior based on current state
        let steering_force = match self.fsm.current_state_name() {
            "wander" => self.execute_wander(graph),
            "pursuit" => {
                if fugitive_visible {
                    // Use Pursuit steering when fugitive is visible
                    self.execute_pursuit_visible(fugitive_pos, fugitive_vel)
                } else if let Some(last_pos) = self.context.last_seen_fugitive_position {
                    // Use pathfinding to last known position
                    self.execute_pursuit_last_known(last_pos, graph)
                } else {
                    Vector2D::from_coords(0.0, 0.0)
                }
            }
            _ => Vector2D::from_coords(0.0, 0.0),
        };

        // Apply physics (Euler integration)
        self.context.velocity =
            (self.context.velocity + steering_force * dt).truncate(self.context.max_speed);

        // Update position
        self.context.position = self.context.position + self.context.velocity * dt;

        // Replan if stuck for too long
        if self.context.stuck_counter > 50 {
            self.context.current_path = None;
            self.context.wander_target = None;
            self.context.stuck_counter = 0;
        }
    }

    /// Execute wander behavior
    fn execute_wander(&mut self, graph: &WeightedGraph) -> Vector2D {
        // Check if we need a new wander target
        if self.context.wander_target.is_none() {
            self.context.wander_target = self.pick_random_node(graph);
            self.context.current_path = None;
        }

        // Check if we've reached the wander target
        if let Some(target_node) = self.context.wander_target {
            if let Some(target_pos) = graph.nodes().get(&target_node).map(|n| n.position()) {
                let distance_to_target = (self.context.position - target_pos).length();
                if distance_to_target < 1.0 {
                    // Reached target, pick a new one
                    self.context.wander_target = self.pick_random_node(graph);
                    self.context.current_path = None;
                }
            }
        }

        // Navigate to the wander target
        if let Some(target_node) = self.context.wander_target {
            self.navigate_to_node(target_node, graph)
        } else {
            Vector2D::from_coords(0.0, 0.0)
        }
    }

    /// Execute pursuit when fugitive is visible
    fn execute_pursuit_visible(&mut self, fugitive_pos: Vector2D, fugitive_vel: Vector2D) -> Vector2D {
        // Use Pursuit steering behavior to intercept fugitive
        // This predicts where the fugitive will be and steers toward that position
        let predicted_pos = self.pursuit_behavior.predict_position(
            self.context.position,
            fugitive_pos,
            fugitive_vel,
        );

        // Use stronger force for direct pursuit
        self.pursuit_behavior.calculate(
            self.context.position,
            self.context.velocity,
            self.context.max_speed,
            self.context.max_force * 1.5, // Extra force for pursuit
            predicted_pos,
        )
    }

    /// Execute pursuit to last known position
    fn execute_pursuit_last_known(&mut self, last_pos: Vector2D, graph: &WeightedGraph) -> Vector2D {
        self.navigate_to_position(last_pos, graph)
    }

    /// Check if the fugitive is visible within the zombie's vision cone
    fn is_fugitive_visible(&self, fugitive_pos: Vector2D, grid: &Grid2D) -> bool {
        // 1. Range check
        let to_fugitive = fugitive_pos - self.context.position;
        let distance = to_fugitive.length();
        if distance > self.context.vision_range {
            return false;
        }

        // 2. Angle check (within cone)
        // Zombie faces in the direction of movement
        let facing = if self.context.velocity.length() > 0.01 {
            self.context.velocity.normalized()
        } else {
            // If stationary, use last known direction or default
            Vector2D::from_coords(1.0, 0.0)
        };

        let to_target = to_fugitive.normalized();
        // angle_between returns angle in degrees (0 to 180)
        let angle_between_degrees = facing.angle_between(&to_target, 1);

        // vision_angle is half-angle in radians, convert to degrees
        // Total cone is 2 * vision_angle
        let vision_half_angle_degrees = self.context.vision_angle.to_degrees();

        // Check if target is within the vision cone
        if angle_between_degrees > vision_half_angle_degrees {
            return false;
        }

        // 3. Line-of-sight check
        self.has_line_of_sight(fugitive_pos, grid)
    }

    /// Check line of sight using Bresenham's algorithm
    fn has_line_of_sight(&self, target_pos: Vector2D, grid: &Grid2D) -> bool {
        let start_cell = match grid.world_to_grid(self.context.position) {
            Some((x, y)) => (x as i32, y as i32),
            None => return false,
        };

        let end_cell = match grid.world_to_grid(target_pos) {
            Some((x, y)) => (x as i32, y as i32),
            None => return false,
        };

        let cells = Self::trace_line(start_cell, end_cell);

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

    /// Bresenham's line algorithm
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

    /// Navigate to a position on the graph
    fn navigate_to_position(&mut self, target_pos: Vector2D, graph: &WeightedGraph) -> Vector2D {
        if let Some((goal_node, _)) = graph.node_at_position(target_pos) {
            self.navigate_to_node(goal_node, graph)
        } else {
            Vector2D::from_coords(0.0, 0.0)
        }
    }

    /// Navigate to a specific node
    fn navigate_to_node(&mut self, goal_node: NodeId, graph: &WeightedGraph) -> Vector2D {
        // Plan path if needed
        if self.context.current_path.is_none() {
            self.plan_path(goal_node, graph);
        }

        // Follow path
        if let Some(waypoint_pos) = self.get_next_waypoint(graph) {
            let force = self.seek_behavior.calculate(
                self.context.position,
                self.context.velocity,
                self.context.max_speed,
                self.context.max_force,
                waypoint_pos,
            );

            // Check if reached waypoint
            if (self.context.position - waypoint_pos).length() < 1.0 {
                self.context.current_waypoint_index += 1;
            }

            force
        } else {
            Vector2D::from_coords(0.0, 0.0)
        }
    }

    /// Plan path using Dijkstra
    fn plan_path(&mut self, goal_node: NodeId, graph: &WeightedGraph) {
        if let Some((start_node, _)) = graph.node_at_position(self.context.position) {
            let pathfinder = PathFinder::new(graph);
            if let Some(path) = pathfinder.dijkstra(start_node, goal_node) {
                self.context.current_path = Some(path.nodes);
                self.context.current_waypoint_index = 0;
            }
        }
    }

    /// Get next waypoint position
    fn get_next_waypoint(&self, graph: &WeightedGraph) -> Option<Vector2D> {
        if let Some(ref path) = self.context.current_path {
            if self.context.current_waypoint_index < path.len() {
                let node_id = path[self.context.current_waypoint_index];
                return graph.nodes().get(&node_id).map(|node| node.position());
            }
        }
        None
    }

    /// Pick a random node for wandering
    fn pick_random_node(&self, graph: &WeightedGraph) -> Option<NodeId> {
        let nodes: Vec<NodeId> = graph.nodes().keys().copied().collect();
        if nodes.is_empty() {
            return None;
        }
        let mut rng = rand::rng();
        let index = rng.random_range(0..nodes.len());
        Some(nodes[index])
    }

    // Public getters
    pub fn position(&self) -> Vector2D {
        self.context.position
    }

    pub fn velocity(&self) -> Vector2D {
        self.context.velocity
    }

    pub fn vision_range(&self) -> f32 {
        self.context.vision_range
    }

    pub fn vision_angle(&self) -> f32 {
        self.context.vision_angle
    }

    pub fn current_path(&self) -> Option<&Vec<NodeId>> {
        self.context.current_path.as_ref()
    }

    pub fn state_name(&self) -> &str {
        self.fsm.current_state_name()
    }

    pub fn last_seen_position(&self) -> Option<Vector2D> {
        self.context.last_seen_fugitive_position
    }
}

/// Serializable snapshot of zombie state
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
    pub fn from_agent(agent: &ZombieAgent, graph: &WeightedGraph) -> Self {
        let path = agent.context.current_path.as_ref().map(|path_nodes| {
            path_nodes
                .iter()
                .filter_map(|node_id| graph.nodes().get(node_id))
                .map(|node| [node.position().x(), node.position().y()])
                .collect()
        });

        ZombieSnapshot {
            position: [agent.context.position.x(), agent.context.position.y()],
            velocity: [agent.context.velocity.x(), agent.context.velocity.y()],
            state: agent.fsm.current_state_name().to_string(),
            vision_range: agent.context.vision_range,
            vision_angle: agent.context.vision_angle,
            last_seen_position: agent
                .context
                .last_seen_fugitive_position
                .map(|pos| [pos.x(), pos.y()]),
            current_path: path,
        }
    }
}

impl From<&ZombieAgent> for ZombieSnapshot {
    fn from(agent: &ZombieAgent) -> Self {
        ZombieSnapshot {
            position: [agent.context.position.x(), agent.context.position.y()],
            velocity: [agent.context.velocity.x(), agent.context.velocity.y()],
            state: agent.fsm.current_state_name().to_string(),
            vision_range: agent.context.vision_range,
            vision_angle: agent.context.vision_angle,
            last_seen_position: agent
                .context
                .last_seen_fugitive_position
                .map(|pos| [pos.x(), pos.y()]),
            current_path: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::maze::grid::CellType;

    #[test]
    fn test_initial_state_is_wander() {
        let zombie = ZombieAgent::new(
            Vector2D::from_coords(5.0, 5.0),
            3.5,
            10.0,
            std::f32::consts::PI / 3.0,
        );
        assert_eq!(zombie.state_name(), "wander");
    }

    #[test]
    fn test_vision_cone_range() {
        let zombie = ZombieAgent::new(
            Vector2D::from_coords(0.0, 0.0),
            3.5,
            10.0,
            std::f32::consts::PI / 3.0,
        );

        let grid = Grid2D::new(20, 20, 1.0, CellType::Walkable);

        let close_pos = Vector2D::from_coords(5.0, 0.0);
        assert!(zombie.is_fugitive_visible(close_pos, &grid));

        let far_pos = Vector2D::from_coords(15.0, 0.0);
        assert!(!zombie.is_fugitive_visible(far_pos, &grid));
    }

    #[test]
    fn test_bresenham_line_tracing() {
        let start = (0, 0);
        let end = (3, 3);
        let cells = ZombieAgent::trace_line(start, end);

        assert!(cells.contains(&(0, 0)));
        assert!(cells.contains(&(1, 1)));
        assert!(cells.contains(&(2, 2)));
        assert!(cells.contains(&(3, 3)));
    }
}
