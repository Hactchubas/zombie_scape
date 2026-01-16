//! Agent implementations for the zombie escape game
//!
//! This module contains the AI logic for game agents:
//! - Fugitive: Uses A* pathfinding and Seek steering to reach the exit
//! - Zombie: Patrols using Wander and pursues fugitive when detected

pub mod fugitive;
pub mod zombie;

pub use fugitive::{FugitiveAgent, FugitiveSnapshot};
pub use zombie::{ZombieAgent, ZombieSnapshot};
