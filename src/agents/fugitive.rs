
use crate::pathfinding::PathFinder;
use crate::{Grid2D, NodeId, Seek, SteeringBehavior, Vector, Vector2D, WeightedGraph, ZombieAgent};
use serde::{Deserialize, Serialize};

/// Fugitive agent that navigates the maze to reach the exit
#[derive(Debug, Clone)]
pub struct FugitiveAgent {
    position: Vector2D,
    velocity: Vector2D,
    max_speed: f32,
    max_force: f32,
    target_exit: NodeId,
    current_path: Option<Vec<NodeId>>,
    current_waypoint_index: usize,
    seek_behavior: Seek,
    stuck_counter: u32, // Counts frames where agent isn't moving
    last_position: Vector2D,
    vision_range: f32,
    vision_angle: f32, // Half-angle in radians
}

impl FugitiveAgent {
    /// Create a new fugitive agent at the given starting position
    pub fn new(
        start_position: Vector2D,
        exit_node: NodeId,
        max_speed: f32,
        vision_range: f32,
        vision_angle: f32,
    ) -> Self {
        FugitiveAgent {
            position: start_position,
            velocity: Vector2D::from_coords(0.0, 0.0),
            max_speed,
            max_force: max_speed * 2.0, // Max force proportional to max speed
            target_exit: exit_node,
            current_path: None,
            current_waypoint_index: 0,
            seek_behavior: Seek::new(),
            stuck_counter: 0,
            last_position: start_position,
            vision_range,
            vision_angle, // Half-angle in radians
        }
    }

    /// Update the fugitive's state
    pub fn update(
        &mut self,
        dt: f32,
        graph: &WeightedGraph,
        grid: &Grid2D,
        zombies: &Vec<ZombieAgent>,
    ) {
        // Check if agent is stuck (not moving)
        let movement = (self.position - self.last_position).length();
        if movement < 0.01 {
            self.stuck_counter += 1;
        } else {
            self.stuck_counter = 0;
        }
        self.last_position = self.position;

        let visible_zombies: Vec<&ZombieAgent> = zombies
            .iter()
            .filter(|z| self.is_zombie_visible(z, grid))
            .collect();

        // Replan if stuck for too long or no path
        if self.current_path.is_none() || visible_zombies.len() > 0 {
            self.plan_path(graph, visible_zombies);
            self.stuck_counter = 0;
        }

        // Get the next waypoint target
        if let Some(target_position) = self.get_next_waypoint(graph) {
            // Use Seek steering behavior to move toward waypoint
            let steering_force = self.seek_behavior.calculate(
                self.position,
                self.velocity,
                self.max_speed,
                self.max_force,
                target_position,
            );

            // Apply steering force (Euler integration)
            self.velocity = (self.velocity + steering_force * dt).truncate(self.max_speed);

            // Update position
            let new_position = self.position + self.velocity * dt;
            self.position = new_position;

            // Check if we reached the current waypoint
            let distance_to_waypoint = (self.position - target_position).length();
            if distance_to_waypoint < 1.0 {
                self.advance_waypoint();
            }
        }
    }

    /// Plan a path from current position to the exit using A*
    fn plan_path(&mut self, graph: &WeightedGraph, visible_sombies: Vec<&ZombieAgent>) {
        // Find the closest node to our current position
        if let Some((start_node_id, _)) = graph.node_at_position(self.position) {
            let mut zombied_graph = graph.clone();
            let node_ids : Vec<NodeId> = visible_sombies
                .iter()
                .filter_map(|z| zombied_graph.node_at_position(z.position()))
                .map(|(node_id, _)| node_id)
                .collect();

            for id in node_ids {
                zombied_graph.remove_node(&id);
            }

            let pathfinder = PathFinder::new(&zombied_graph);

            // Use A* to find path to exit
            if let Some(path) = pathfinder.a_star(start_node_id, self.target_exit) {
                self.current_path = Some(path.nodes);
                self.current_waypoint_index = 0;
            }
        }
    }

    /// Get the position of the next waypoint along the path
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

    /// Get the current position of the fugitive
    pub fn position(&self) -> Vector2D {
        self.position
    }

    /// Get the current velocity of the fugitive
    pub fn velocity(&self) -> Vector2D {
        self.velocity
    }

    fn is_zombie_visible(&self, zombie: &ZombieAgent, grid: &Grid2D) -> bool {
        // 1. Range check
        let zombie_position = zombie.position();
        let fugitive_position = self.position();

        let to_zombie = zombie_position - fugitive_position;
        let distance = to_zombie.length();
        if distance > self.vision_range {
            return false;
        }

        // 2. Angle check (within cone)
        let facing = if self.velocity.length() > 0.01 {
            self.velocity.normalized()
        } else {
            // Default facing direction if stationary (facing right)
            Vector2D::from_coords(1.0, 0.0)
        };

        let to_target = to_zombie.normalized();
        // angle_between returns angle in degrees (0 to 180)
        let angle_between_degrees = facing.angle_between(&to_target, 1);

        // vision_angle is half-angle in radians, convert to degrees
        let vision_half_angle_degrees = self.vision_angle.to_degrees();

        // Check if target is within the vision cone
        if angle_between_degrees > vision_half_angle_degrees {
            return false;
        }

        // 3. Line-of-sight check (no walls blocking)
        self.has_line_of_sight(zombie_position, grid)
    }

    fn has_line_of_sight(&self, zombie_position: Vector2D, grid: &Grid2D) -> bool {
        // Convert world positions to grid coordinates
        let start_cell = match grid.world_to_grid(self.position) {
            Some((x, y)) => (x as i32, y as i32),
            None => return false, // Out of bounds
        };

        let end_cell = match grid.world_to_grid(zombie_position) {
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
}

/// Serializable snapshot of fugitive state for network transmission
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FugitiveSnapshot {
    pub position: [f32; 2],
    pub velocity: [f32; 2],
    pub current_path: Option<Vec<[f32; 2]>>,
    pub vision_range: f32,
    pub vision_angle: f32
}

impl FugitiveSnapshot {
    pub fn from_agent(agent: &FugitiveAgent, graph: &WeightedGraph) -> Self {
        let path : Option<Vec<[f32; 2]>> = agent.current_path.as_ref().map(|path_nodes| {
            path_nodes
                .iter()
                .filter_map(|node_id| graph.nodes().get(node_id))
                .map(|node| [node.position().x(), node.position().y()])
                .collect()
        });
        FugitiveSnapshot {
            position: [agent.position.x(), agent.position.y()],
            velocity: [agent.velocity.x(), agent.velocity.y()],
            current_path: path,
            vision_range: agent.vision_range,
            vision_angle: agent.vision_angle
        }
    }
    
}

