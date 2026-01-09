// Maze module - graph representation and generation
pub mod graph;
pub mod grid;
pub mod generator;

// Re-export commonly used types
pub use graph::WeightedGraph;
pub use grid::{Grid2D, CellType};
pub use generator::{MazeGenerator, RecursiveBacktracker};
