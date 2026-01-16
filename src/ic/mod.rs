//! Artificial Intelligence Techniques Module
//!
//! This module contains implementations of various AI techniques used in the zombie_scape simulation:
//!
//! - **Finite State Machine (FSM)**: Reactive AI for zombie agents using the State Pattern
//! - **Behavior Trees (BT)**: Planned for future implementation (strategic AI for fugitive)
//! - **Fuzzy Logic**: Planned for future implementation (dynamic speed control)
//!
//! # Current Implementation
//!
//! ## Finite State Machine
//!
//! The FSM implementation uses the **State Pattern** for clean, extensible state management.
//! Each state is a separate type implementing the `State` trait, avoiding monolithic switch
//! statements and making it easy to add new states.
//!
//! See `finite_machine_state` module for details.
//!
//! # Future Modules
//!
//! - `behavior_tree`: Hierarchical decision-making for the fugitive agent
//! - `fuzzy_logic`: Continuous control systems for smooth agent behavior

// Re-export FSM types for convenience
pub mod finite_machine_state;

pub use finite_machine_state::{State, StateMachine};
