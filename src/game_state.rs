use crate::maze::BraidedMazeGenerator;
use crate::{Grid2D, MazeGenerator, NodeType, Vector2D, WeightedGraph};
use crate::agents::{FugitiveAgent, ZombieAgent};
use serde::{Deserialize, Serialize};

/// Game configuration parameters
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GameConfig {
    pub maze_width: usize,
    pub maze_height: usize,
    pub zombie_count: usize,
    pub fugitive_speed: f32,
    pub zombie_speed: f32,
    pub capture_radius: f32,
    pub maze_seed: Option<u64>,
    #[serde(default = "default_cell_size")]
    pub cell_size: f32,
    #[serde(default = "default_zombie_vision_range")]
    pub zombie_vision_range: f32,
    #[serde(default = "default_zombie_vision_angle")]
    pub zombie_vision_angle: f32,
    #[serde(default = "default_fugitive_vision_range")]
    pub fugitive_vision_range: f32,
    #[serde(default = "default_fugitive_vision_angle")]
    pub fugitive_vision_angle: f32,
    #[serde(default = "default_braid_probability")]
    pub braid_probability: f32,
}

fn default_cell_size() -> f32 {
    1.0
}

fn default_zombie_vision_range() -> f32 {
    4.0 // Can see 8 units ahead
}
fn default_fugitive_vision_range() -> f32 {
    5.0 // Can see 10 units ahead (fugitive has better vision)
}

fn default_zombie_vision_angle() -> f32 {
    std::f32::consts::PI / 3.0 // 60 degrees half-angle (π/3 radians) = 120 degree cone
}
fn default_fugitive_vision_angle() -> f32 {
    std::f32::consts::PI / 2.0 // 90 degrees half-angle (π/2 radians) = 180 degree cone
}

fn default_braid_probability() -> f32 {
    0.3 // 30% chance of adding loops (moderate connectivity)
}

impl Default for GameConfig {
    fn default() -> Self {
        GameConfig {
            maze_width: 15,
            maze_height: 15,
            zombie_count: 0,
            fugitive_speed: 5.0,
            zombie_speed: 3.5,
            capture_radius: 1.0,
            maze_seed: Some(42),
            cell_size: 1.0,
            fugitive_vision_range: default_fugitive_vision_range(),
            fugitive_vision_angle: default_fugitive_vision_angle(),
            zombie_vision_range: default_zombie_vision_range(),
            zombie_vision_angle: default_zombie_vision_angle(),
            braid_probability: default_braid_probability(),
        }
    }
}

/// Game status
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GameStatus {
    Running,
    FugitiveWon,
    ZombiesCaptured,
}

/// Main game state containing maze, agents, and game status
#[derive(Debug)]
pub struct GameState {
    pub grid: Grid2D,
    pub graph: WeightedGraph,
    pub fugitive: FugitiveAgent,
    pub zombies: Vec<ZombieAgent>,
    pub status: GameStatus,
    pub current_step: u64,
    pub config: GameConfig,
}

impl GameState {
    /// Calculate vision range based on maze dimensions
    fn calculate_vision_range(maze_width: usize, maze_height: usize, cell_size: f32, factor: f32) -> f32 {
        let maze_diagonal = ((maze_width.pow(2) + maze_height.pow(2)) as f32).sqrt() * cell_size;
        maze_diagonal * factor
    }

    /// Create a new game state with the given configuration
    pub fn new(mut config: GameConfig) -> Self {
        // Calculate vision ranges based on maze size if not explicitly set
        // Use a heuristic: zombie sees ~20% of maze diagonal, fugitive ~25%
        let maze_diagonal = Self::calculate_vision_range(
            config.maze_width,
            config.maze_height,
            config.cell_size,
            1.0,
        );

        // If using default vision values, scale them based on maze size
        // Clamped to reasonable min/max values
        if (config.zombie_vision_range - 4.0).abs() < 0.1 {
            config.zombie_vision_range = (maze_diagonal * 0.20).max(4.0).min(8.0);
        }
        if (config.fugitive_vision_range - 5.0).abs() < 0.1 {
            config.fugitive_vision_range = (maze_diagonal * 0.25).max(5.0).min(10.0);
        }
        // Generate maze
        let mut maze_gen = if let Some(seed) = config.maze_seed {
            BraidedMazeGenerator::new_seeded(
                config.maze_width,
                config.maze_height,
                config.cell_size,
                config.braid_probability,
                seed,
            )
        } else {
            BraidedMazeGenerator::new(
                config.maze_width,
                config.maze_height,
                config.cell_size,
                config.braid_probability,
            )
        };

        let (grid, graph) = maze_gen.generate();

        // Find start and exit nodes
        let start_node = graph
            .nodes()
            .values()
            .find(|n| n.node_type() == NodeType::Start)
            .expect("Maze must have a start node");

        let exit_node = graph
            .nodes()
            .values()
            .find(|n| n.node_type() == NodeType::Exit)
            .expect("Maze must have an exit node");

        // Create fugitive at start position
        let fugitive = FugitiveAgent::new(
            start_node.position(),
            exit_node.id(),
            config.fugitive_speed,
            config.fugitive_vision_range,
            config.fugitive_vision_angle
        );

        // Spawn zombies at random corridor/intersection positions
        let zombies = Self::spawn_zombies(&config, &graph, start_node.id(), exit_node.id());

        GameState {
            grid,
            graph,
            fugitive,
            zombies,
            status: GameStatus::Running,
            current_step: 0,
            config,
        }
    }

    /// Spawn zombies at random valid positions in the maze
    ///
    /// Spawns zombies at random corridor or intersection nodes, avoiding the start
    /// and exit nodes to give the fugitive a fair chance.
    ///
    /// # Arguments
    ///
    /// * `config` - Game configuration (zombie count, speed, vision parameters)
    /// * `graph` - Maze graph to find valid spawn positions
    /// * `start_id` - Start node ID (to avoid spawning too close to fugitive)
    /// * `exit_id` - Exit node ID (to avoid blocking the goal)
    ///
    /// # Returns
    ///
    /// Vector of initialized zombie agents
    fn spawn_zombies(
        config: &GameConfig,
        graph: &WeightedGraph,
        start_id: crate::NodeId,
        exit_id: crate::NodeId,
    ) -> Vec<ZombieAgent> {
        use rand::seq::SliceRandom;
        use rand::SeedableRng;

        if config.zombie_count == 0 {
            return Vec::new();
        }

        // Get all valid spawn locations (corridors, intersections, dead ends)
        // Exclude Start and Exit nodes
        let mut valid_positions: Vec<Vector2D> = graph
            .nodes()
            .values()
            .filter(|node| {
                node.id() != start_id
                    && node.id() != exit_id
                    && (node.node_type() == NodeType::Corridor
                        || node.node_type() == NodeType::Intersection
                        || node.node_type() == NodeType::DeadEnd)
            })
            .map(|node| node.position())
            .collect();

        // Shuffle positions for random placement
        if let Some(seed) = config.maze_seed {
            let mut rng = rand::rngs::StdRng::seed_from_u64(seed + 1000); // Offset seed for different randomness
            valid_positions.shuffle(&mut rng);
        } else {
            let mut rng = rand::rng();
            valid_positions.shuffle(&mut rng);
        }

        // Spawn zombies at the first N valid positions
        let spawn_count = config.zombie_count.min(valid_positions.len());
        valid_positions
            .into_iter()
            .take(spawn_count)
            .map(|pos| {
                ZombieAgent::new(
                    pos,
                    config.zombie_speed,
                    config.zombie_vision_range,
                    config.zombie_vision_angle,
                )
            })
            .collect()
    }

    /// Advance the simulation by one timestep
    pub fn step(&mut self, dt: f32) {
        if self.status != GameStatus::Running {
            return;
        }

        // Update fugitive
        self.fugitive.update(dt, &self.graph, &self.grid, &self.zombies);

        // Update zombies
        for zombie in &mut self.zombies {
            zombie.update(
                dt,
                &self.grid,
                &self.graph,
                self.fugitive.position(),
                self.fugitive.velocity(),
            );
        }

        // Check win/loss conditions
        self.check_win_conditions();

        self.current_step += 1;
    }

    /// Check if the game has ended
    fn check_win_conditions(&mut self) {
        // Check if fugitive reached exit
        let exit_node = self.graph
            .nodes()
            .values()
            .find(|n| n.node_type() == NodeType::Exit)
            .expect("Maze must have an exit node");

        let distance_to_exit = (self.fugitive.position() - exit_node.position()).length();

        // Win if fugitive is within 0.5 units of exit
        if distance_to_exit < 0.5 {
            self.status = GameStatus::FugitiveWon;
            return;
        }

        // Check if any zombie caught the fugitive
        for zombie in &self.zombies {
            let distance = (self.fugitive.position() - zombie.position()).length();
            if distance < self.config.capture_radius {
                self.status = GameStatus::ZombiesCaptured;
                return;
            }
        }
    }

    /// Get the start position from the maze
    pub fn start_position(&self) -> Vector2D {
        self.graph
            .nodes()
            .values()
            .find(|n| n.node_type() == NodeType::Start)
            .expect("Maze must have a start node")
            .position()
    }

    /// Get the exit position from the maze
    pub fn exit_position(&self) -> Vector2D {
        self.graph
            .nodes()
            .values()
            .find(|n| n.node_type() == NodeType::Exit)
            .expect("Maze must have an exit node")
            .position()
    }
}
