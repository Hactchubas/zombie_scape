// 2D grid representation for maze
//
// Used for:
// - Spatial queries (wall detection, line-of-sight)
// - Maze generation
// - Rendering/visualization

use crate::Vector2D;
use serde::{Deserialize, Serialize};

/// Type of cell in the grid
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CellType {
    /// Empty space that agents can walk through
    Walkable,
    /// Solid wall that blocks movement and vision
    Wall,
}

/// 2D grid with fixed cell size for spatial queries
///
/// Design:
/// - Row-major storage: cells[y][x] for cache-friendly access
/// - Configurable cell size for different resolutions
/// - Coordinate conversions between grid space and world space
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Grid2D {
    /// Number of columns
    width: usize,
    /// Number of rows
    height: usize,
    /// Size of each cell in world units
    cell_size: f32,
    /// Grid cells stored row-major: cells[row][col] = cells[y][x]
    cells: Vec<Vec<CellType>>,
}

impl Grid2D {
    /// Create a new grid filled with a default cell type
    ///
    /// # Arguments
    /// * `width` - Number of columns
    /// * `height` - Number of rows
    /// * `cell_size` - Size of each cell in world units (e.g., 1.0)
    /// * `default_cell` - Initial value for all cells
    pub fn new(width: usize, height: usize, cell_size: f32, default_cell: CellType) -> Self {
        assert!(width > 0, "Grid width must be positive");
        assert!(height > 0, "Grid height must be positive");
        assert!(cell_size > 0.0, "Cell size must be positive");

        let cells = vec![vec![default_cell; width]; height];

        Grid2D {
            width,
            height,
            cell_size,
            cells,
        }
    }

    /// Create a grid filled with walls
    pub fn new_filled_walls(width: usize, height: usize, cell_size: f32) -> Self {
        Self::new(width, height, cell_size, CellType::Wall)
    }

    /// Create a grid filled with walkable space
    pub fn new_empty(width: usize, height: usize, cell_size: f32) -> Self {
        Self::new(width, height, cell_size, CellType::Walkable)
    }

    /// Get grid width (number of columns)
    pub fn width(&self) -> usize {
        self.width
    }

    /// Get grid height (number of rows)
    pub fn height(&self) -> usize {
        self.height
    }

    /// Get cell size in world units
    pub fn cell_size(&self) -> f32 {
        self.cell_size
    }

    /// Get cell at grid coordinates (x, y)
    ///
    /// Returns None if coordinates are out of bounds
    pub fn get_cell(&self, x: usize, y: usize) -> Option<CellType> {
        if x < self.width && y < self.height {
            Some(self.cells[y][x])
        } else {
            None
        }
    }

    /// Set cell at grid coordinates (x, y)
    ///
    /// Returns true if successful, false if out of bounds
    pub fn set_cell(&mut self, x: usize, y: usize, cell_type: CellType) -> bool {
        if x < self.width && y < self.height {
            self.cells[y][x] = cell_type;
            true
        } else {
            false
        }
    }

    /// Check if grid coordinates are within bounds
    pub fn in_bounds(&self, x: usize, y: usize) -> bool {
        x < self.width && y < self.height
    }

    /// Check if grid coordinates are within bounds (signed version)
    pub fn in_bounds_signed(&self, x: i32, y: i32) -> bool {
        x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height
    }

    /// Convert world coordinates to grid coordinates
    ///
    /// Returns None if world position is outside grid bounds
    pub fn world_to_grid(&self, position: Vector2D) -> Option<(usize, usize)> {
        let x = (position.x() / self.cell_size).floor() as i32;
        let y = (position.y() / self.cell_size).floor() as i32;

        if self.in_bounds_signed(x, y) {
            Some((x as usize, y as usize))
        } else {
            None
        }
    }

    /// Convert grid coordinates to world coordinates (cell center)
    pub fn grid_to_world(&self, x: usize, y: usize) -> Vector2D {
        let world_x = (x as f32 + 0.5) * self.cell_size;
        let world_y = (y as f32 + 0.5) * self.cell_size;
        Vector2D::from_coords(world_x, world_y)
    }

    /// Get cell type at world position
    pub fn get_cell_at_position(&self, position: Vector2D) -> Option<CellType> {
        self.world_to_grid(position)
            .and_then(|(x, y)| self.get_cell(x, y))
    }

    /// Check if a world position is walkable
    pub fn is_walkable(&self, position: Vector2D) -> bool {
        self.get_cell_at_position(position) == Some(CellType::Walkable)
    }

    /// Check if a world position is a wall
    pub fn is_wall(&self, position: Vector2D) -> bool {
        self.get_cell_at_position(position) == Some(CellType::Wall)
    }

    /// Get all neighbor coordinates (4-connected: up, down, left, right)
    pub fn get_neighbors_4(&self, x: usize, y: usize) -> Vec<(usize, usize)> {
        let mut neighbors = Vec::with_capacity(4);
        let x_i32 = x as i32;
        let y_i32 = y as i32;

        // Up, Down, Left, Right
        for (dx, dy) in [(0, -1), (0, 1), (-1, 0), (1, 0)] {
            let nx = x_i32 + dx;
            let ny = y_i32 + dy;

            if self.in_bounds_signed(nx, ny) {
                neighbors.push((nx as usize, ny as usize));
            }
        }

        neighbors
    }

    /// Get all neighbor coordinates (8-connected: includes diagonals)
    pub fn get_neighbors_8(&self, x: usize, y: usize) -> Vec<(usize, usize)> {
        let mut neighbors = Vec::with_capacity(8);
        let x_i32 = x as i32;
        let y_i32 = y as i32;

        // All 8 directions
        for dy in -1..=1 {
            for dx in -1..=1 {
                if dx == 0 && dy == 0 {
                    continue; // Skip center
                }

                let nx = x_i32 + dx;
                let ny = y_i32 + dy;

                if self.in_bounds_signed(nx, ny) {
                    neighbors.push((nx as usize, ny as usize));
                }
            }
        }

        neighbors
    }

    /// Count walkable neighbors (4-connected)
    pub fn count_walkable_neighbors(&self, x: usize, y: usize) -> usize {
        self.get_neighbors_4(x, y)
            .iter()
            .filter(|(nx, ny)| self.get_cell(*nx, *ny) == Some(CellType::Walkable))
            .count()
    }

    /// Fill the entire grid with a cell type
    pub fn fill(&mut self, cell_type: CellType) {
        for row in &mut self.cells {
            for cell in row {
                *cell = cell_type;
            }
        }
    }

    /// Get total world width
    pub fn world_width(&self) -> f32 {
        self.width as f32 * self.cell_size
    }

    /// Get total world height
    pub fn world_height(&self) -> f32 {
        self.height as f32 * self.cell_size
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_grid_creation() {
        let grid = Grid2D::new(10, 20, 1.0, CellType::Wall);
        assert_eq!(grid.width(), 10);
        assert_eq!(grid.height(), 20);
        assert_eq!(grid.cell_size(), 1.0);
        assert_eq!(grid.get_cell(0, 0), Some(CellType::Wall));
    }

    #[test]
    fn test_grid_filled_walls() {
        let grid = Grid2D::new_filled_walls(5, 5, 1.0);
        assert_eq!(grid.get_cell(2, 2), Some(CellType::Wall));
    }

    #[test]
    fn test_grid_empty() {
        let grid = Grid2D::new_empty(5, 5, 1.0);
        assert_eq!(grid.get_cell(2, 2), Some(CellType::Walkable));
    }

    #[test]
    fn test_set_get_cell() {
        let mut grid = Grid2D::new_empty(5, 5, 1.0);
        assert!(grid.set_cell(2, 3, CellType::Wall));
        assert_eq!(grid.get_cell(2, 3), Some(CellType::Wall));
    }

    #[test]
    fn test_out_of_bounds() {
        let grid = Grid2D::new_empty(5, 5, 1.0);
        assert_eq!(grid.get_cell(10, 10), None);
        assert!(!grid.in_bounds(5, 0));
        assert!(!grid.in_bounds(0, 5));
    }

    #[test]
    fn test_world_to_grid_conversion() {
        let grid = Grid2D::new_empty(10, 10, 1.0);

        // Cell (0, 0) contains world positions [0.0, 1.0) x [0.0, 1.0)
        assert_eq!(grid.world_to_grid(Vector2D::from_coords(0.0, 0.0)), Some((0, 0)));
        assert_eq!(grid.world_to_grid(Vector2D::from_coords(0.5, 0.5)), Some((0, 0)));
        assert_eq!(grid.world_to_grid(Vector2D::from_coords(0.99, 0.99)), Some((0, 0)));

        // Cell (1, 1)
        assert_eq!(grid.world_to_grid(Vector2D::from_coords(1.0, 1.0)), Some((1, 1)));
        assert_eq!(grid.world_to_grid(Vector2D::from_coords(1.5, 1.5)), Some((1, 1)));

        // Cell (9, 9) - last cell
        assert_eq!(grid.world_to_grid(Vector2D::from_coords(9.5, 9.5)), Some((9, 9)));
    }

    #[test]
    fn test_world_to_grid_out_of_bounds() {
        let grid = Grid2D::new_empty(10, 10, 1.0);

        // Out of bounds
        assert_eq!(grid.world_to_grid(Vector2D::from_coords(-1.0, 0.0)), None);
        assert_eq!(grid.world_to_grid(Vector2D::from_coords(0.0, -1.0)), None);
        assert_eq!(grid.world_to_grid(Vector2D::from_coords(10.0, 0.0)), None);
        assert_eq!(grid.world_to_grid(Vector2D::from_coords(0.0, 10.0)), None);
    }

    #[test]
    fn test_grid_to_world_conversion() {
        let grid = Grid2D::new_empty(10, 10, 1.0);

        // Centers of cells
        assert_eq!(grid.grid_to_world(0, 0), Vector2D::from_coords(0.5, 0.5));
        assert_eq!(grid.grid_to_world(1, 1), Vector2D::from_coords(1.5, 1.5));
        assert_eq!(grid.grid_to_world(9, 9), Vector2D::from_coords(9.5, 9.5));
    }

    #[test]
    fn test_grid_to_world_with_different_cell_size() {
        let grid = Grid2D::new_empty(10, 10, 2.0);

        // With cell_size = 2.0, centers are at 1.0, 3.0, 5.0, ...
        assert_eq!(grid.grid_to_world(0, 0), Vector2D::from_coords(1.0, 1.0));
        assert_eq!(grid.grid_to_world(1, 1), Vector2D::from_coords(3.0, 3.0));
    }

    #[test]
    fn test_round_trip_conversion() {
        let grid = Grid2D::new_empty(10, 10, 1.0);

        // Grid -> World -> Grid should return original
        let world_pos = grid.grid_to_world(5, 7);
        let grid_pos = grid.world_to_grid(world_pos).unwrap();
        assert_eq!(grid_pos, (5, 7));
    }

    #[test]
    fn test_get_cell_at_position() {
        let mut grid = Grid2D::new_empty(5, 5, 1.0);
        grid.set_cell(2, 3, CellType::Wall);

        let pos = grid.grid_to_world(2, 3);
        assert_eq!(grid.get_cell_at_position(pos), Some(CellType::Wall));
    }

    #[test]
    fn test_is_walkable_is_wall() {
        let mut grid = Grid2D::new_empty(5, 5, 1.0);
        grid.set_cell(2, 2, CellType::Wall);

        let walkable_pos = grid.grid_to_world(1, 1);
        let wall_pos = grid.grid_to_world(2, 2);

        assert!(grid.is_walkable(walkable_pos));
        assert!(!grid.is_walkable(wall_pos));
        assert!(grid.is_wall(wall_pos));
        assert!(!grid.is_wall(walkable_pos));
    }

    #[test]
    fn test_get_neighbors_4() {
        let grid = Grid2D::new_empty(5, 5, 1.0);

        // Center cell has 4 neighbors
        let neighbors = grid.get_neighbors_4(2, 2);
        assert_eq!(neighbors.len(), 4);
        assert!(neighbors.contains(&(2, 1))); // Up
        assert!(neighbors.contains(&(2, 3))); // Down
        assert!(neighbors.contains(&(1, 2))); // Left
        assert!(neighbors.contains(&(3, 2))); // Right

        // Corner cell has 2 neighbors
        let neighbors = grid.get_neighbors_4(0, 0);
        assert_eq!(neighbors.len(), 2);
        assert!(neighbors.contains(&(1, 0))); // Right
        assert!(neighbors.contains(&(0, 1))); // Down
    }

    #[test]
    fn test_get_neighbors_8() {
        let grid = Grid2D::new_empty(5, 5, 1.0);

        // Center cell has 8 neighbors
        let neighbors = grid.get_neighbors_8(2, 2);
        assert_eq!(neighbors.len(), 8);

        // Corner cell has 3 neighbors
        let neighbors = grid.get_neighbors_8(0, 0);
        assert_eq!(neighbors.len(), 3);
    }

    #[test]
    fn test_count_walkable_neighbors() {
        let mut grid = Grid2D::new_empty(5, 5, 1.0);

        // Surround (2,2) with walls except one side
        grid.set_cell(2, 1, CellType::Wall); // Up
        grid.set_cell(2, 3, CellType::Wall); // Down
        grid.set_cell(1, 2, CellType::Wall); // Left
        // (3, 2) remains walkable (Right)

        assert_eq!(grid.count_walkable_neighbors(2, 2), 1);
    }

    #[test]
    fn test_fill() {
        let mut grid = Grid2D::new_empty(5, 5, 1.0);
        grid.fill(CellType::Wall);

        for y in 0..5 {
            for x in 0..5 {
                assert_eq!(grid.get_cell(x, y), Some(CellType::Wall));
            }
        }
    }

    #[test]
    fn test_world_dimensions() {
        let grid = Grid2D::new_empty(10, 20, 2.5);
        assert_eq!(grid.world_width(), 25.0);
        assert_eq!(grid.world_height(), 50.0);
    }

    #[test]
    #[should_panic(expected = "Grid width must be positive")]
    fn test_zero_width_panics() {
        Grid2D::new(0, 10, 1.0, CellType::Walkable);
    }

    #[test]
    #[should_panic(expected = "Grid height must be positive")]
    fn test_zero_height_panics() {
        Grid2D::new(10, 0, 1.0, CellType::Walkable);
    }

    #[test]
    #[should_panic(expected = "Cell size must be positive")]
    fn test_zero_cell_size_panics() {
        Grid2D::new(10, 10, 0.0, CellType::Walkable);
    }
}
