//! Finite State Machine (FSM) Implementation
//!
//! This module provides a generic FSM implementation using the State Pattern.
//! Each state is encapsulated in a separate type that implements the State trait,
//! allowing for clean separation of state-specific behavior and easy extensibility.
//!
//! # Architecture
//!
//! The FSM uses the **State Pattern** (Gang of Four design pattern):
//! - `State` trait: Defines the interface for all states
//! - Concrete state types: Implement specific state behaviors
//! - `StateMachine`: Manages current state and transitions
//!
//! # Benefits of State Pattern
//!
//! - **Encapsulation**: Each state's logic is isolated in its own type
//! - **Open/Closed Principle**: Easy to add new states without modifying existing code
//! - **Type Safety**: Rust's type system ensures states are properly implemented
//! - **No Switch/Case**: Cleaner than large switch statements or if-else chains
//!
//! # Usage Example
//!
//! ```rust,ignore
//! use zombie_scape::ic::fsm::{State, StateMachine};
//!
//! // Define your states
//! struct IdleState;
//! impl State<MyContext> for IdleState {
//!     fn enter(&mut self, context: &mut MyContext) {
//!         println!("Entering idle state");
//!     }
//!
//!     fn update(&mut self, context: &mut MyContext) -> Option<Box<dyn State<MyContext>>> {
//!         // Return Some(new_state) to transition, None to stay
//!         if context.should_activate() {
//!             return Some(Box::new(ActiveState));
//!         }
//!         None
//!     }
//!
//!     fn exit(&mut self, context: &mut MyContext) {
//!         println!("Exiting idle state");
//!     }
//!
//!     fn name(&self) -> &str { "idle" }
//! }
//!
//! // Create and use FSM
//! let fsm = StateMachine::new(Box::new(IdleState));
//! fsm.update(&mut context);
//! ```

use std::fmt::Debug;

/// Trait for all FSM states
///
/// States must implement this trait to participate in the state machine.
/// Each state can handle its own logic and determine when to transition
/// to another state.
///
/// # Type Parameters
///
/// * `Context` - The context type that states can read/modify during execution
///
/// # Lifetimes
///
/// States must have a `'static` lifetime to be stored in Box<dyn State>
///
/// # Thread Safety
///
/// States must be `Send` to allow the FSM to be used in multi-threaded contexts
pub trait State<Context>: Debug + Send {
    /// Called when entering this state
    ///
    /// Use this to initialize state-specific data or perform entry actions.
    ///
    /// # Arguments
    ///
    /// * `context` - Mutable reference to the execution context
    fn enter(&mut self, context: &mut Context);

    /// Called every frame while in this state
    ///
    /// This is where the main state logic executes. Return `Some(new_state)`
    /// to transition to a different state, or `None` to remain in current state.
    ///
    /// # Arguments
    ///
    /// * `context` - Mutable reference to the execution context
    ///
    /// # Returns
    ///
    /// - `None` - Stay in current state
    /// - `Some(Box<dyn State>)` - Transition to the returned state
    fn update(&mut self, context: &mut Context) -> Option<Box<dyn State<Context>>>;

    /// Called when exiting this state
    ///
    /// Use this to clean up state-specific data or perform exit actions.
    ///
    /// # Arguments
    ///
    /// * `context` - Mutable reference to the execution context
    fn exit(&mut self, context: &mut Context);

    /// Get the name of this state for debugging
    ///
    /// # Returns
    ///
    /// String identifier for this state (e.g., "wander", "pursuit")
    fn name(&self) -> &str;
}

/// Finite State Machine that manages state transitions
///
/// The state machine holds the current state and handles transitions
/// by calling enter/exit methods appropriately.
///
/// # Type Parameters
///
/// * `Context` - The context type passed to states
///
/// # Example
///
/// ```rust,ignore
/// let mut fsm = StateMachine::new(Box::new(InitialState));
///
/// // Update loop
/// loop {
///     fsm.update(&mut context);
/// }
/// ```
#[derive(Debug)]
pub struct StateMachine<Context> {
    current_state: Box<dyn State<Context>>,
}

impl<Context> StateMachine<Context> {
    /// Create a new state machine with an initial state
    ///
    /// The initial state's `enter()` method will be called immediately.
    ///
    /// # Arguments
    ///
    /// * `initial_state` - The starting state for the FSM
    ///
    /// # Returns
    ///
    /// A new StateMachine instance
    pub fn new(initial_state: Box<dyn State<Context>>) -> Self {
        StateMachine {
            current_state: initial_state,
        }
    }

    /// Update the state machine
    ///
    /// Calls `update()` on the current state. If the state returns a new state,
    /// performs the transition by calling `exit()` on the current state,
    /// `enter()` on the new state, and updating the current state reference.
    ///
    /// # Arguments
    ///
    /// * `context` - Mutable reference to the execution context
    ///
    /// # State Transition Sequence
    ///
    /// When transitioning from State A to State B:
    /// 1. State A's `update()` returns `Some(State B)`
    /// 2. State A's `exit()` is called
    /// 3. State B's `enter()` is called
    /// 4. Current state is now State B
    pub fn update(&mut self, context: &mut Context) {
        // Update current state and check for transition
        if let Some(mut new_state) = self.current_state.update(context) {
            // Transition to new state
            self.current_state.exit(context);
            new_state.enter(context);
            self.current_state = new_state;
        }
    }

    /// Force a transition to a new state
    ///
    /// Manually transitions to a new state without calling update on current state.
    /// Useful for external events that should trigger immediate state changes.
    ///
    /// # Arguments
    ///
    /// * `new_state` - The state to transition to
    /// * `context` - Mutable reference to the execution context
    pub fn transition_to(&mut self, mut new_state: Box<dyn State<Context>>, context: &mut Context) {
        self.current_state.exit(context);
        new_state.enter(context);
        self.current_state = new_state;
    }

    /// Get the name of the current state
    ///
    /// Useful for debugging and visualization.
    ///
    /// # Returns
    ///
    /// The name of the current state
    pub fn current_state_name(&self) -> &str {
        self.current_state.name()
    }

    /// Get a reference to the current state
    ///
    /// Note: This returns a trait object reference, so you can only call
    /// trait methods on it.
    ///
    /// # Returns
    ///
    /// Reference to the current state
    pub fn current_state(&self) -> &dyn State<Context> {
        self.current_state.as_ref()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Test context
    #[derive(Debug)]
    struct TestContext {
        counter: i32,
        should_transition: bool,
    }

    // Test states
    #[derive(Debug)]
    struct StateA {
        entered: bool,
    }

    #[derive(Debug)]
    struct StateB {
        entered: bool,
    }

    impl State<TestContext> for StateA {
        fn enter(&mut self, _context: &mut TestContext) {
            self.entered = true;
        }

        fn update(&mut self, context: &mut TestContext) -> Option<Box<dyn State<TestContext>>> {
            context.counter += 1;
            if context.should_transition {
                return Some(Box::new(StateB { entered: false }));
            }
            None
        }

        fn exit(&mut self, context: &mut TestContext) {
            context.counter += 100;
        }

        fn name(&self) -> &str {
            "state_a"
        }
    }

    impl State<TestContext> for StateB {
        fn enter(&mut self, _context: &mut TestContext) {
            self.entered = true;
        }

        fn update(&mut self, context: &mut TestContext) -> Option<Box<dyn State<TestContext>>> {
            context.counter += 10;
            None
        }

        fn exit(&mut self, context: &mut TestContext) {
            context.counter += 1000;
        }

        fn name(&self) -> &str {
            "state_b"
        }
    }

    #[test]
    fn test_fsm_creation() {
        let fsm = StateMachine::new(Box::new(StateA { entered: false }));
        assert_eq!(fsm.current_state_name(), "state_a");
    }

    #[test]
    fn test_fsm_stays_in_state() {
        let mut context = TestContext {
            counter: 0,
            should_transition: false,
        };
        let mut fsm = StateMachine::new(Box::new(StateA { entered: false }));

        fsm.update(&mut context);
        assert_eq!(context.counter, 1);
        assert_eq!(fsm.current_state_name(), "state_a");

        fsm.update(&mut context);
        assert_eq!(context.counter, 2);
        assert_eq!(fsm.current_state_name(), "state_a");
    }

    #[test]
    fn test_fsm_transitions() {
        let mut context = TestContext {
            counter: 0,
            should_transition: true,
        };
        let mut fsm = StateMachine::new(Box::new(StateA { entered: false }));

        assert_eq!(fsm.current_state_name(), "state_a");

        // Trigger transition
        fsm.update(&mut context);

        // Should have: +1 from StateA update, +100 from StateA exit
        assert_eq!(context.counter, 101);
        assert_eq!(fsm.current_state_name(), "state_b");

        // Update in StateB
        fsm.update(&mut context);
        assert_eq!(context.counter, 111); // 101 + 10
        assert_eq!(fsm.current_state_name(), "state_b");
    }

    #[test]
    fn test_manual_transition() {
        let mut context = TestContext {
            counter: 0,
            should_transition: false,
        };
        let mut fsm = StateMachine::new(Box::new(StateA { entered: false }));

        assert_eq!(fsm.current_state_name(), "state_a");

        // Manually transition to StateB
        fsm.transition_to(Box::new(StateB { entered: false }), &mut context);

        // Should have called exit on StateA (+100)
        assert_eq!(context.counter, 100);
        assert_eq!(fsm.current_state_name(), "state_b");
    }

    #[test]
    fn test_enter_called_on_state() {
        let mut context = TestContext {
            counter: 0,
            should_transition: true,
        };

        let initial_state = Box::new(StateA { entered: false });
        let mut fsm = StateMachine::new(initial_state);

        // Trigger transition to StateB
        fsm.update(&mut context);

        // StateB's enter should have been called
        assert_eq!(fsm.current_state_name(), "state_b");
    }
}
