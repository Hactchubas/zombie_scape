//! Steering Behaviors for Autonomous Agent Movement
//!
//! This module implements Reynolds' steering behaviors for smooth, realistic agent movement.
//! Steering behaviors operate on continuous Vector2D positions and produce forces that
//! guide agent movement through acceleration and velocity updates.
//!
//! # Overview
//!
//! Steering behaviors bridge the gap between high-level navigation (pathfinding) and
//! low-level movement execution. Each behavior calculates a steering force based on
//! the agent's current state and desired outcome.
//!
//! # Core Concepts
//!
//! - **Desired Velocity**: Where the agent wants to go at maximum speed
//! - **Steering Force**: `desired_velocity - current_velocity`
//! - **Force Truncation**: All forces are limited by `max_force` to prevent unrealistic acceleration
//!
//! # Available Behaviors
//!
//! - **Seek**: Move toward a static target position
//! - **Flee**: Move away from a threat position
//! - **Evade**: Predictively escape from a moving pursuer
//! - **Pursuit**: Predictively intercept a moving target
//! - **Wander**: Semi-random exploration with smooth direction changes
//!
//! # Usage
//!
//! ```rust,ignore
//! use zombie_scape::steering::{Seek, SteeringBehavior};
//! use zombie_scape::Vector2D;
//!
//! let seek = Seek::new();
//! let agent_pos = Vector2D::from_coords(10.0, 10.0);
//! let agent_vel = Vector2D::from_coords(1.0, 0.0);
//! let target = Vector2D::from_coords(20.0, 15.0);
//!
//! let force = seek.calculate(agent_pos, agent_vel, 5.0, 2.0, target);
//! // Apply force to agent: velocity += force * dt
//! ```

use crate::{Vector, Vector2D};

/// Trait for all steering behaviors
///
/// A steering behavior calculates a force vector that should be applied to an agent
/// to achieve a desired movement pattern. The force is always truncated to `max_force`
/// to ensure realistic acceleration limits.
pub trait SteeringBehavior {
    /// Calculate the steering force for this behavior
    ///
    /// # Arguments
    ///
    /// * `position` - Current agent position in world coordinates
    /// * `velocity` - Current agent velocity vector
    /// * `max_speed` - Maximum speed the agent can move at
    /// * `max_force` - Maximum force that can be applied (acceleration limit)
    /// * `target` - Target-specific data (position, other agent state, etc.)
    ///
    /// # Returns
    ///
    /// A force vector that should be added to the agent's velocity.
    /// The force is guaranteed to be ≤ max_force in magnitude.
    fn calculate(
        &self,
        position: Vector2D,
        velocity: Vector2D,
        max_speed: f32,
        max_force: f32,
        target: Vector2D,
    ) -> Vector2D;
}

/// Seek behavior - move toward a static target
///
/// The most basic steering behavior. Calculates the desired velocity toward
/// the target and returns the steering force needed to achieve it.
///
/// # Algorithm
///
/// 1. Calculate desired velocity: `(target - position).normalized() * max_speed`
/// 2. Calculate steering force: `desired_velocity - current_velocity`
/// 3. Truncate to max_force
///
/// # Use Cases
///
/// - Moving toward a waypoint on a path
/// - Approaching a specific location
/// - Foundation for more complex behaviors
#[derive(Debug, Clone, Copy)]
pub struct Seek;

impl Seek {
    /// Create a new Seek behavior
    pub fn new() -> Self {
        Self
    }
}

impl Default for Seek {
    fn default() -> Self {
        Self::new()
    }
}

impl SteeringBehavior for Seek {
    fn calculate(
        &self,
        position: Vector2D,
        velocity: Vector2D,
        max_speed: f32,
        max_force: f32,
        target: Vector2D,
    ) -> Vector2D {
        // Calculate desired velocity toward target
        let desired = target - position;

        // If already at target, no force needed
        if desired.length() < 0.001 {
            return Vector2D::from_coords(0.0, 0.0);
        }

        // Scale to max_speed
        let desired_velocity = desired.normalized() * max_speed;

        // Calculate steering force
        let steering = desired_velocity - velocity;

        // Truncate to max_force
        steering.truncate(max_force)
    }
}

/// Flee behavior - move away from a threat
///
/// The opposite of Seek. Calculates the desired velocity away from
/// the threat and returns the steering force needed.
///
/// # Algorithm
///
/// 1. Calculate desired velocity: `(position - threat).normalized() * max_speed`
/// 2. Calculate steering force: `desired_velocity - current_velocity`
/// 3. Truncate to max_force
///
/// # Use Cases
///
/// - Escaping from an immediate threat
/// - Foundation for Evade behavior
/// - Panic response to danger
#[derive(Debug, Clone, Copy)]
pub struct Flee;

impl Flee {
    /// Create a new Flee behavior
    pub fn new() -> Self {
        Self
    }
}

impl Default for Flee {
    fn default() -> Self {
        Self::new()
    }
}

impl SteeringBehavior for Flee {
    fn calculate(
        &self,
        position: Vector2D,
        velocity: Vector2D,
        max_speed: f32,
        max_force: f32,
        threat: Vector2D,
    ) -> Vector2D {
        // Calculate desired velocity away from threat
        let desired = position - threat;

        // If threat is at same position, flee in current direction or random
        if desired.length() < 0.001 {
            // If not moving, can't determine flee direction
            if velocity.length() < 0.001 {
                return Vector2D::from_coords(0.0, 0.0);
            }
            // Continue in current direction
            return (velocity.normalized() * max_speed - velocity).truncate(max_force);
        }

        // Scale to max_speed
        let desired_velocity = desired.normalized() * max_speed;

        // Calculate steering force
        let steering = desired_velocity - velocity;

        // Truncate to max_force
        steering.truncate(max_force)
    }
}

/// Evade behavior - predictively escape from a moving pursuer
///
/// An intelligent escape behavior that predicts where the pursuer will be
/// and flees from that predicted position instead of the current position.
/// This results in more effective evasion.
///
/// # Algorithm
///
/// 1. Predict pursuer's future position: `pursuer_pos + pursuer_vel * look_ahead_time`
/// 2. Flee from the predicted position
/// 3. Look-ahead time is proportional to distance (closer = more urgent)
///
/// # Use Cases
///
/// - Fugitive escaping from zombies (main use case)
/// - Any scenario requiring intelligent escape
/// - More effective than simple Flee
///
/// # Parameters
///
/// The `target` parameter should encode both pursuer position and velocity.
/// For this implementation, we pass the predicted position directly.
#[derive(Debug, Clone, Copy)]
pub struct Evade {
    /// Maximum look-ahead time for prediction (in time steps)
    pub max_look_ahead: f32,
}

impl Evade {
    /// Create a new Evade behavior with default look-ahead
    pub fn new() -> Self {
        Self {
            max_look_ahead: 2.0, // Predict 2 time steps ahead
        }
    }

    /// Create an Evade behavior with custom look-ahead time
    pub fn with_look_ahead(max_look_ahead: f32) -> Self {
        Self { max_look_ahead }
    }

    /// Calculate predicted pursuer position
    ///
    /// # Arguments
    ///
    /// * `position` - Current agent position
    /// * `pursuer_pos` - Current pursuer position
    /// * `pursuer_vel` - Pursuer's velocity vector
    ///
    /// # Returns
    ///
    /// Predicted future position of the pursuer
    pub fn predict_position(
        &self,
        position: Vector2D,
        pursuer_pos: Vector2D,
        pursuer_vel: Vector2D,
    ) -> Vector2D {
        let to_pursuer = pursuer_pos - position;
        let distance = to_pursuer.length();

        // If pursuer is not moving, just use current position
        let pursuer_speed = pursuer_vel.length();
        if pursuer_speed < 0.001 {
            return pursuer_pos;
        }

        // Calculate look-ahead time based on distance and pursuer speed
        // Closer pursuers get shorter look-ahead (more reactive)
        let look_ahead_time = (distance / pursuer_speed).min(self.max_look_ahead);

        // Predict future position
        pursuer_pos + pursuer_vel * look_ahead_time
    }
}

impl Default for Evade {
    fn default() -> Self {
        Self::new()
    }
}

impl SteeringBehavior for Evade {
    /// Calculate evade force
    ///
    /// Note: For simplicity, the `target` parameter is treated as the pursuer's
    /// current position. In a full implementation with access to pursuer velocity,
    /// you would pass both position and velocity.
    fn calculate(
        &self,
        position: Vector2D,
        velocity: Vector2D,
        max_speed: f32,
        max_force: f32,
        pursuer_pos: Vector2D,
    ) -> Vector2D {
        // For this simplified version, we flee from current position
        // In full implementation, would predict future position
        // (Requires passing pursuer velocity, which isn't in trait signature)

        let flee = Flee::new();
        flee.calculate(position, velocity, max_speed, max_force, pursuer_pos)
    }
}

/// Pursuit behavior - predictively intercept a moving target
///
/// An intelligent chase behavior that predicts where the target will be
/// and seeks that predicted position for interception. More effective
/// than simple Seek for catching moving targets.
///
/// # Algorithm
///
/// 1. Predict target's future position: `target_pos + target_vel * look_ahead_time`
/// 2. Seek the predicted position
/// 3. Look-ahead time is proportional to distance
///
/// # Use Cases
///
/// - Zombie chasing the fugitive (main use case)
/// - Any interception scenario
/// - More effective than simple Seek for moving targets
#[derive(Debug, Clone, Copy)]
pub struct Pursuit {
    /// Maximum look-ahead time for prediction
    pub max_look_ahead: f32,
}

impl Pursuit {
    /// Create a new Pursuit behavior with default look-ahead
    pub fn new() -> Self {
        Self {
            max_look_ahead: 2.0, // Predict 2 time steps ahead
        }
    }

    /// Create a Pursuit behavior with custom look-ahead time
    pub fn with_look_ahead(max_look_ahead: f32) -> Self {
        Self { max_look_ahead }
    }

    /// Calculate predicted target position
    ///
    /// # Arguments
    ///
    /// * `position` - Current agent position
    /// * `target_pos` - Current target position
    /// * `target_vel` - Target's velocity vector
    ///
    /// # Returns
    ///
    /// Predicted future position of the target
    pub fn predict_position(
        &self,
        position: Vector2D,
        target_pos: Vector2D,
        target_vel: Vector2D,
    ) -> Vector2D {
        let to_target = target_pos - position;
        let distance = to_target.length();

        // If target is not moving, just seek current position
        let target_speed = target_vel.length();
        if target_speed < 0.001 {
            return target_pos;
        }

        // Calculate look-ahead time based on distance and target speed
        let look_ahead_time = (distance / target_speed).min(self.max_look_ahead);

        // Predict future position
        target_pos + target_vel * look_ahead_time
    }
}

impl Default for Pursuit {
    fn default() -> Self {
        Self::new()
    }
}

impl SteeringBehavior for Pursuit {
    /// Calculate pursuit force
    ///
    /// Note: For simplicity, the `target` parameter is treated as the target's
    /// current position. See `predict_position()` for full predictive version.
    fn calculate(
        &self,
        position: Vector2D,
        velocity: Vector2D,
        max_speed: f32,
        max_force: f32,
        target_pos: Vector2D,
    ) -> Vector2D {
        // For this simplified version, we seek current position
        // In full implementation with target velocity, would predict future position

        let seek = Seek::new();
        seek.calculate(position, velocity, max_speed, max_force, target_pos)
    }
}

/// Wander behavior - semi-random exploration with smooth direction changes
///
/// Creates organic, life-like movement patterns for exploration. Uses a "wander circle"
/// in front of the agent with a point on its circumference as the seek target.
/// The angle to this point changes gradually, creating smooth, natural turns.
///
/// # Algorithm
///
/// 1. Project a circle ahead of the agent (wander_distance away)
/// 2. Pick a point on the circle's circumference (wander_angle)
/// 3. Seek that point
/// 4. Randomly adjust wander_angle for next frame
///
/// # Use Cases
///
/// - Zombie patrol behavior when no target is visible
/// - Exploration of unknown areas
/// - Creating life-like idle movement
///
/// # State
///
/// Unlike other behaviors, Wander maintains state (current_angle) that
/// evolves over time, creating smooth, continuous curves.
#[derive(Debug, Clone, Copy)]
pub struct Wander {
    /// Distance ahead to project the wander circle
    pub circle_distance: f32,
    /// Radius of the wander circle
    pub circle_radius: f32,
    /// Current angle on the wander circle (in radians)
    pub current_angle: f32,
    /// Maximum random change to angle per update (in radians)
    pub angle_change: f32,
}

impl Wander {
    /// Create a new Wander behavior with default parameters
    pub fn new() -> Self {
        Self {
            circle_distance: 2.0,
            circle_radius: 1.0,
            current_angle: 0.0,
            angle_change: 0.3, // ~17 degrees max change per frame
        }
    }

    /// Create a Wander behavior with custom parameters
    pub fn with_params(
        circle_distance: f32,
        circle_radius: f32,
        angle_change: f32,
    ) -> Self {
        Self {
            circle_distance,
            circle_radius,
            current_angle: 0.0,
            angle_change,
        }
    }

    /// Update the wander angle with a random change
    ///
    /// This should be called once per frame to evolve the wander direction.
    /// Uses a simple deterministic "random" based on current angle for reproducibility.
    pub fn update_angle(&mut self) {
        // Simple pseudo-random change based on current angle
        // In production, would use proper RNG
        let change = ((self.current_angle * 12.9898).sin() * 43758.55 ).fract() * 2.0 - 1.0;
        self.current_angle += change * self.angle_change;

        // Normalize to [0, 2π]
        use std::f32::consts::PI;
        while self.current_angle > 2.0 * PI {
            self.current_angle -= 2.0 * PI;
        }
        while self.current_angle < 0.0 {
            self.current_angle += 2.0 * PI;
        }
    }

    /// Calculate the wander target point
    ///
    /// Projects the wander circle ahead and picks a point on its circumference.
    pub fn calculate_target(&self, position: Vector2D, velocity: Vector2D) -> Vector2D {
        // Get normalized direction (or default forward if not moving)
        let direction = if velocity.length() > 0.001 {
            velocity.normalized()
        } else {
            Vector2D::from_coords(1.0, 0.0) // Default to right
        };

        // Calculate circle center (ahead of agent)
        let circle_center = position + direction * self.circle_distance;

        let offset_x = self.circle_radius * self.current_angle.cos();
        let offset_y = self.circle_radius * self.current_angle.sin();

        // Rotate offset by direction angle
        let dir_angle = direction.y.atan2(direction.x);
        let rotated_x = offset_x * dir_angle.cos() - offset_y * dir_angle.sin();
        let rotated_y = offset_x * dir_angle.sin() + offset_y * dir_angle.cos();

        circle_center + Vector2D::from_coords(rotated_x, rotated_y)
    }
}

impl Default for Wander {
    fn default() -> Self {
        Self::new()
    }
}

impl SteeringBehavior for Wander {
    /// Calculate wander force
    ///
    /// Note: This is a simplified version. For stateful wander, use
    /// `calculate_target()` and `update_angle()` separately.
    fn calculate(
        &self,
        position: Vector2D,
        velocity: Vector2D,
        max_speed: f32,
        max_force: f32,
        _target: Vector2D, // Unused for wander
    ) -> Vector2D {
        let wander_target = self.calculate_target(position, velocity);
        let seek = Seek::new();
        seek.calculate(position, velocity, max_speed, max_force, wander_target)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Helper to check if vector magnitude is approximately equal
    fn approx_eq(a: f32, b: f32, epsilon: f32) -> bool {
        (a - b).abs() < epsilon
    }

    #[test]
    fn test_seek_toward_target() {
        let seek = Seek::new();
        let pos = Vector2D::from_coords(0.0, 0.0);
        let vel = Vector2D::from_coords(0.0, 0.0);
        let target = Vector2D::from_coords(10.0, 0.0);

        let force = seek.calculate(pos, vel, 5.0, 2.0, target);

        // Should point toward target (positive x direction)
        assert!(force.x > 0.0);
        assert!(approx_eq(force.y, 0.0, 0.001));
        // Should not exceed max_force
        assert!(force.length() <= 2.0 + 0.001);
    }

    #[test]
    fn test_seek_at_target() {
        let seek = Seek::new();
        let pos = Vector2D::from_coords(5.0, 5.0);
        let vel = Vector2D::from_coords(1.0, 0.0);
        let target = Vector2D::from_coords(5.0, 5.0); // Same as position

        let force = seek.calculate(pos, vel, 5.0, 2.0, target);

        // Should produce zero force when at target
        assert!(approx_eq(force.length(), 0.0, 0.001));
    }

    #[test]
    fn test_flee_away_from_threat() {
        let flee = Flee::new();
        let pos = Vector2D::from_coords(5.0, 5.0);
        let vel = Vector2D::from_coords(0.0, 0.0);
        let threat = Vector2D::from_coords(0.0, 5.0);

        let force = flee.calculate(pos, vel, 5.0, 2.0, threat);

        // Should point away from threat (positive x direction)
        assert!(force.x > 0.0);
        assert!(approx_eq(force.y, 0.0, 0.1)); // Allow small epsilon for floating point
        // Should not exceed max_force
        assert!(force.length() <= 2.0 + 0.001);
    }

    #[test]
    fn test_steering_respects_max_force() {
        let seek = Seek::new();
        let pos = Vector2D::from_coords(0.0, 0.0);
        let vel = Vector2D::from_coords(0.0, 0.0);
        let target = Vector2D::from_coords(100.0, 100.0); // Very far
        let max_force = 1.5;

        let force = seek.calculate(pos, vel, 10.0, max_force, target);

        // Force should be truncated to max_force
        assert!(approx_eq(force.length(), max_force, 0.001));
    }

    #[test]
    fn test_wander_produces_forward_movement() {
        let wander = Wander::new();
        let pos = Vector2D::from_coords(0.0, 0.0);
        let vel = Vector2D::from_coords(2.0, 0.0); // Moving right

        let target = wander.calculate_target(pos, vel);

        // Wander target should be ahead (positive x)
        assert!(target.x > pos.x);
    }

    #[test]
    fn test_evade_uses_flee() {
        let evade = Evade::new();
        let pos = Vector2D::from_coords(10.0, 10.0);
        let vel = Vector2D::from_coords(0.0, 0.0);
        let pursuer = Vector2D::from_coords(5.0, 10.0);

        let force = evade.calculate(pos, vel, 5.0, 2.0, pursuer);

        // Should flee away from pursuer (positive x direction)
        assert!(force.x > 0.0);
        assert!(force.length() <= 2.0 + 0.001);
    }

    #[test]
    fn test_pursuit_uses_seek() {
        let pursuit = Pursuit::new();
        let pos = Vector2D::from_coords(0.0, 0.0);
        let vel = Vector2D::from_coords(0.0, 0.0);
        let target = Vector2D::from_coords(10.0, 5.0);

        let force = pursuit.calculate(pos, vel, 5.0, 2.0, target);

        // Should seek toward target
        assert!(force.x > 0.0);
        assert!(force.y > 0.0);
        assert!(force.length() <= 2.0 + 0.001);
    }
}
