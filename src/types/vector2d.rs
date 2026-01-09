use std::{
    f32::consts::PI,
    ops::{Add, Mul, Sub},
};

use serde::{Serialize, Deserialize};
use crate::traits::Vector;


#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Vector2D {
    pub x: f32,
    pub y: f32,
}

impl Vector2D {
    /// Create a new Vector2D from x and y coordinates
    pub fn from_coords(x: f32, y: f32) -> Self {
        Self { x, y }
    }

    /// Get the x component
    pub fn x(&self) -> f32 {
        self.x
    }

    /// Get the y component
    pub fn y(&self) -> f32 {
        self.y
    }

    /// Calculate the squared length (faster than length when comparing distances)
    pub fn length_squared(&self) -> f32 {
        self.x * self.x + self.y * self.y
    }

    /// Calculate the length/magnitude of the vector
    pub fn length(&self) -> f32 {
        self.length_squared().sqrt()
    }

    /// Truncate the vector to a maximum length
    pub fn truncate(&self, max: f32) -> Self {
        let len = self.length();
        if len > max && len > 0.0 {
            Self {
                x: self.x * max / len,
                y: self.y * max / len,
            }
        } else {
            *self
        }
    }
}

impl Vector for Vector2D {
    fn new(dims: Vec<f32>) -> Self {
        if dims.len() >= 2 {
            Self { x: dims[0], y: dims[1] }
        } else if dims.len() == 1 {
            Self { x: dims[0], y: 0.0 }
        } else {
            Self { x: 0.0, y: 0.0 }
        }
    }

    fn get(&self, index: usize) -> Option<f32> {
        match index {
            0 => Some(self.x),
            1 => Some(self.y),
            _ => None,
        }
    }

    /// Return the number of dimensions of a Vector (always 2 for Vector2D)
    fn cardinality(&self) -> usize {
        2
    }

    /// Return if the value of dimension { r } is positive
    fn signal_in_r(&self, r: usize) -> bool {
        match r {
            0 => self.x > 0.0,
            1 => self.y > 0.0,
            _ => false,
        }
    }

    /// Return the modulus (length) of Self
    fn modulus(&self) -> f32 {
        self.length()
    }

    /// Return the unitary (normalized) vector of Self
    fn unit(&self) -> Self {
        let len = self.length();
        if len > 0.0 {
            Self {
                x: self.x / len,
                y: self.y / len,
            }
        } else {
            Self { x: 0.0, y: 0.0 }
        }
    }

    /// Cross product for 2D vectors returns a scalar (z-component of 3D cross product)
    fn cross(&self, other: &Self) -> Self {
        // For 2D vectors, cross product is a scalar representing z-component
        // We return it as a vector with z in the "x" component for compatibility
        let z = self.x * other.y - self.y * other.x;
        Self { x: z, y: 0.0 }
    }

    /// Dot product
    fn dot(&self, other: &Self) -> f32 {
        self.x * other.x + self.y * other.y
    }

    /// Project self onto other
    fn projected_at(&self, other: &Self) -> Self {
        let unit_other = other.unit();
        let scalar = self.dot(&unit_other);
        Self {
            x: unit_other.x * scalar,
            y: unit_other.y * scalar,
        }
    }

    /// Decompose self into components parallel and perpendicular to other
    /// Returns (perpendicular, parallel)
    fn decompose(&self, other: &Self) -> (Self, Self) {
        let parallel = self.projected_at(other);
        let perpendicular = Self {
            x: self.x - parallel.x,
            y: self.y - parallel.y,
        };
        (perpendicular, parallel)
    }

    /// Parameterized reaction: alpha * perpendicular_component + beta * parallel_component
    fn parameterized_reaction(&self, alpha: f32, other: &Self, beta: f32) -> Self {
        let (perp, parallel) = self.decompose(other);
        Self {
            x: perp.x * alpha + parallel.x * (-beta),
            y: perp.y * alpha + parallel.y * (-beta),
        }
    }

    /// Return the normalized (unitary) vector
    fn normalized(&self) -> Self {
        self.unit()
    }

    /// Angle between vectors using dot product (in degrees)
    fn angle_dot(&self, other: &Self) -> f32 {
        let mag_a = self.length();
        let mag_b = other.length();
        if mag_a == 0.0 || mag_b == 0.0 {
            return 0.0;
        }
        let mut cos_theta = self.dot(other) / (mag_a * mag_b);
        cos_theta = cos_theta.clamp(-1.0, 1.0);
        cos_theta.acos() * 180.0 / PI
    }

    /// Angle between vectors using cross product (in degrees)
    fn angle_cross(&self, other: &Self) -> f32 {
        let mag_a = self.length();
        let mag_b = other.length();
        if mag_a == 0.0 || mag_b == 0.0 {
            return 0.0;
        }
        let cross = self.cross(other);
        let mut sin_theta = cross.x / (mag_a * mag_b);
        sin_theta = sin_theta.clamp(-1.0, 1.0);
        sin_theta.asin() * 180.0 / PI
    }

    /// Angle between vectors using both methods (signed angle in degrees)
    fn angle_both(&self, other: &Self) -> f32 {
        let dot_angle = self.angle_dot(other);
        let cross_angle = self.angle_cross(other);
        dot_angle * cross_angle.signum()
    }

    /// Calculate angle between vectors with specified method
    /// method: 1 = dot, 2 = cross, 3 = both
    fn angle_between(&self, other: &Self, method: usize) -> f32 {
        match method {
            1 => self.angle_dot(other),
            2 => self.angle_cross(other),
            3 => self.angle_both(other),
            _ => self.angle_dot(other), // Default to dot
        }
    }

    /// Calculate pseudo-angle (fast approximation) in range [0, 4)
    fn pseudo_angle(&self) -> f32 {
        if self.x == 0.0 && self.y == 0.0 {
            return 0.0;
        }

        let norm = self.unit();
        let (x, y) = (norm.x, norm.y);

        match (x >= 0.0, y >= 0.0) {
            (true, true) => y / (x + y),
            (false, true) => 1.0 - x / (-x + y),
            (false, false) => 2.0 + (-y) / (-x - y),
            (true, false) => 3.0 + x / (x - y),
        }
    }

    /// Calculate pseudo-angle between two vectors in range [0, 8)
    fn pseudo_angle_between(&self, other: Self) -> f32 {
        let pa1 = self.pseudo_angle();
        let pa2 = other.pseudo_angle();
        let diff = pa2 - pa1;
        if diff < 0.0 {
            diff + 8.0
        } else {
            diff
        }
    }
}

// Addition operators
impl Add for Vector2D {
    type Output = Self;
    fn add(self, other: Self) -> Self::Output {
        Self {
            x: self.x + other.x,
            y: self.y + other.y,
        }
    }
}

impl Add<&Vector2D> for Vector2D {
    type Output = Vector2D;
    fn add(self, other: &Vector2D) -> Self::Output {
        Self {
            x: self.x + other.x,
            y: self.y + other.y,
        }
    }
}

impl Add<Vector2D> for &Vector2D {
    type Output = Vector2D;
    fn add(self, other: Vector2D) -> Self::Output {
        Vector2D {
            x: self.x + other.x,
            y: self.y + other.y,
        }
    }
}

impl Add<&Vector2D> for &Vector2D {
    type Output = Vector2D;
    fn add(self, other: &Vector2D) -> Self::Output {
        Vector2D {
            x: self.x + other.x,
            y: self.y + other.y,
        }
    }
}

// Subtraction operators
impl Sub for Vector2D {
    type Output = Self;
    fn sub(self, other: Self) -> Self::Output {
        Self {
            x: self.x - other.x,
            y: self.y - other.y,
        }
    }
}

impl Sub<&Vector2D> for Vector2D {
    type Output = Vector2D;
    fn sub(self, other: &Vector2D) -> Self::Output {
        Self {
            x: self.x - other.x,
            y: self.y - other.y,
        }
    }
}

impl Sub<Vector2D> for &Vector2D {
    type Output = Vector2D;
    fn sub(self, other: Vector2D) -> Self::Output {
        Vector2D {
            x: self.x - other.x,
            y: self.y - other.y,
        }
    }
}

impl Sub<&Vector2D> for &Vector2D {
    type Output = Vector2D;
    fn sub(self, other: &Vector2D) -> Self::Output {
        Vector2D {
            x: self.x - other.x,
            y: self.y - other.y,
        }
    }
}

// Multiplication by scalar
impl Mul<f32> for Vector2D {
    type Output = Self;
    fn mul(self, scalar: f32) -> Self::Output {
        Self {
            x: self.x * scalar,
            y: self.y * scalar,
        }
    }
}

impl Mul<f32> for &Vector2D {
    type Output = Vector2D;
    fn mul(self, scalar: f32) -> Self::Output {
        Vector2D {
            x: self.x * scalar,
            y: self.y * scalar,
        }
    }
}

// Scalar * Vector2D
impl Mul<Vector2D> for f32 {
    type Output = Vector2D;
    fn mul(self, vec: Vector2D) -> Self::Output {
        Vector2D {
            x: vec.x * self,
            y: vec.y * self,
        }
    }
}

impl Mul<&Vector2D> for f32 {
    type Output = Vector2D;
    fn mul(self, vec: &Vector2D) -> Self::Output {
        Vector2D {
            x: vec.x * self,
            y: vec.y * self,
        }
    }
}

// Division by scalar
impl std::ops::Div<f32> for Vector2D {
    type Output = Self;
    fn div(self, scalar: f32) -> Self::Output {
        Self {
            x: self.x / scalar,
            y: self.y / scalar,
        }
    }
}

impl std::ops::Div<f32> for &Vector2D {
    type Output = Vector2D;
    fn div(self, scalar: f32) -> Self::Output {
        Vector2D {
            x: self.x / scalar,
            y: self.y / scalar,
        }
    }
}

// Negation
impl std::ops::Neg for Vector2D {
    type Output = Self;
    fn neg(self) -> Self::Output {
        Self {
            x: -self.x,
            y: -self.y,
        }
    }
}

impl std::ops::Neg for &Vector2D {
    type Output = Vector2D;
    fn neg(self) -> Self::Output {
        Vector2D {
            x: -self.x,
            y: -self.y,
        }
    }
}

// PartialEq is already derived, but we can keep Eq
impl Eq for Vector2D {}

// Hash implementation for use in HashMaps
impl std::hash::Hash for Vector2D {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        state.write_u32(self.x.to_bits());
        state.write_u32(self.y.to_bits());
    }
}

// Tests
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_vector_creation() {
        let v = Vector2D::from_coords(3.0, 4.0);
        assert_eq!(v.x, 3.0);
        assert_eq!(v.y, 4.0);
    }

    #[test]
    fn test_vector_length() {
        let v = Vector2D::from_coords(3.0, 4.0);
        assert_eq!(v.length(), 5.0);
    }

    #[test]
    fn test_vector_addition() {
        let v1 = Vector2D::from_coords(1.0, 2.0);
        let v2 = Vector2D::from_coords(3.0, 4.0);
        let result = v1 + v2;
        assert_eq!(result.x, 4.0);
        assert_eq!(result.y, 6.0);
    }

    #[test]
    fn test_vector_subtraction() {
        let v1 = Vector2D::from_coords(5.0, 7.0);
        let v2 = Vector2D::from_coords(2.0, 3.0);
        let result = v1 - v2;
        assert_eq!(result.x, 3.0);
        assert_eq!(result.y, 4.0);
    }

    #[test]
    fn test_scalar_multiplication() {
        let v = Vector2D::from_coords(2.0, 3.0);
        let result = v * 2.0;
        assert_eq!(result.x, 4.0);
        assert_eq!(result.y, 6.0);
    }

    #[test]
    fn test_dot_product() {
        let v1 = Vector2D::from_coords(1.0, 2.0);
        let v2 = Vector2D::from_coords(3.0, 4.0);
        assert_eq!(v1.dot(&v2), 11.0);
    }

    #[test]
    fn test_normalization() {
        let v = Vector2D::from_coords(3.0, 4.0);
        let normalized = v.normalized();
        assert!((normalized.length() - 1.0).abs() < 0.0001);
    }

    #[test]
    fn test_truncate() {
        let v = Vector2D::from_coords(3.0, 4.0); // length = 5.0
        let truncated = v.truncate(3.0);
        assert!((truncated.length() - 3.0).abs() < 0.0001);
    }
}
