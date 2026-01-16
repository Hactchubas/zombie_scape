// Core modules
pub mod traits;
pub mod types;
pub mod maze;
pub mod pathfinding;
pub mod steering;
pub mod game_state;
pub mod agents;
pub mod ic;

// Re-export commonly used types
pub use types::{Vector2D, Node, NodeId, NodeType, Edge};
pub use traits::{MazeGenerator, Vector};
pub use maze::{WeightedGraph, Grid2D, CellType, RecursiveBacktracker};

// Re-export steering behaviors
pub use steering::{
    SteeringBehavior, Seek, Flee, Evade, Pursuit, Wander,
};

// Re-export game state and agents
pub use game_state::{GameState, GameStatus, GameConfig};
pub use agents::{FugitiveAgent, ZombieAgent, FugitiveSnapshot, ZombieSnapshot};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_vector2d_basic() {
        let v = Vector2D::from_coords(3.0, 4.0);
        assert_eq!(v.length(), 5.0);
    }
}
