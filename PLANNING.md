# Zombie Scape - AI Simulation Library Implementation Plan

## Project Overview

Building a Rust library for "Fugitive vs. Zombies" AI simulation with pure functional state management. The library implements multiple AI techniques: Behavior Trees, Finite State Machines, Fuzzy Logic, pathfinding (A*, Dijkstra), and steering behaviors.

**Target:** Full implementation, real-time capable (30-60 steps/sec), pure simulation logic (no rendering).

## Architecture Summary

**Core API:** `pub fn step(state: GameState) -> GameState` - Pure functional state transitions

**Module Structure:**
```
src/
├── lib.rs              # Public API
├── types.rs            # Position, Vector2D primitives
├── game_state.rs       # GameState struct + step()
├── agents/             # Fugitive + Zombie agents
├── ai/                 # BT, FSM, Fuzzy Logic
├── pathfinding/        # A*, Dijkstra
├── steering/           # Movement behaviors
└── maze/               # Graph + Grid + Generator
```

## Implementation Phases

### Phase 1: Foundation & Data Structures (Priority 1)

**Goal:** Core types and environment representation

**Files to create:**
- `src/types.rs` (~100 lines)
  - `Position { x: f32, y: f32 }`
  - `Vector2D { x: f32, y: f32 }` with operators (+, -, *, /)
  - Methods: `length()`, `normalized()`, `truncate()`, `dot()`
  - Tests for all vector operations

- `src/maze/mod.rs` + `src/maze/graph.rs` (~300 lines)
  - `WeightedGraph` with nodes and edges
  - `Node { id, position, node_type }` (Intersection, Corridor, Exit, DeadEnd)
  - `Edge { to: NodeId, weight: f32 }`
  - Graph adjacency structure with `HashMap`
  - Helper: `node_at_position()` for spatial queries
  - Tests for graph construction and traversal

- `src/maze/grid.rs` (~200 lines)
  - `Grid2D { width, height, cells: Vec<Vec<CellType>> }`
  - `CellType` enum (Walkable, Wall)
  - Grid-to-world and world-to-grid conversions
  - Tests for coordinate conversions

- `src/maze/generator.rs` (~400 lines)
  - **Recursive Backtracker algorithm** (user choice)
  - `MazeGenerator` trait for extensibility
  - `generate() -> (Grid2D, WeightedGraph)` returns both representations
  - Ensures valid maze with path to exit
  - Tests for maze validity (all nodes reachable)

**Dependencies to add to Cargo.toml:**
```toml
rand = "0.8"                    # For maze generation
indexmap = "2.5"                # For ordered hashmaps
serde = { version = "1.0", features = ["derive"] }
serde_json = "1.0"              # For state serialization
```

**Acceptance:** Can generate valid maze, convert to graph, query grid cells

---

### Phase 2: Pathfinding (Priority 2)

**Goal:** A* and Dijkstra for agent navigation

**Files to create:**
- `src/pathfinding/mod.rs` (~50 lines)
  - `trait Pathfinder { fn find_path(&self, graph, start, goal) -> Option<Path> }`
  - `Path { nodes: Vec<NodeId>, total_cost: f32 }`

- `src/pathfinding/heuristics.rs` (~100 lines)
  - `trait Heuristic { fn estimate(&self, from, to, graph) -> f32 }`
  - `EuclideanHeuristic` implementation (for A*)
  - `ManhattanHeuristic` implementation (alternative)

- `src/pathfinding/astar.rs` (~250 lines)
  - A* implementation with `BinaryHeap` priority queue
  - Uses heuristic for guided search
  - Early exit when goal found
  - Path reconstruction from parent map
  - Tests: finds shortest path, faster than Dijkstra on large graphs

- `src/pathfinding/dijkstra.rs` (~200 lines)
  - Dijkstra implementation (guaranteed shortest path)
  - No heuristic, explores uniformly
  - Tests: finds shortest path, handles disconnected graphs

**Dependencies to add:**
```toml
priority-queue = "2.1"          # For A* open set
```

**Acceptance:** Both algorithms find optimal paths, A* is faster with good heuristic

---

### Phase 3: Steering Behaviors (Priority 3)

**Goal:** Smooth, realistic movement for agents

**Files to create:**
- `src/steering/mod.rs` (~100 lines)
  - `trait SteeringBehavior { fn calculate(&self, agent, context) -> Vector2D }`
  - `trait MovingAgent { position(), velocity(), max_speed(), max_force() }`
  - `SteeringContext<'a> { maze, other_agents }`

- `src/steering/seek.rs` (~100 lines)
  - Basic approach toward target
  - `desired_velocity = (target - position).normalized() * max_speed`
  - `steering_force = desired_velocity - current_velocity`
  - Tests: force points toward target, respects max_force

- `src/steering/flee.rs` (~100 lines)
  - Basic escape from threat
  - Opposite of seek
  - Tests: force points away from threat

- `src/steering/evade.rs` (~150 lines)
  - **Predictive escape** (Fugitive uses this)
  - Predicts future threat position based on velocity
  - Flees from predicted position, not current
  - Tests: evades predicted position, more effective than simple flee

- `src/steering/pursuit.rs` (~150 lines)
  - **Predictive chase** (Zombie uses this)
  - Predicts future target position
  - Seeks predicted position for interception
  - Tests: intercepts moving target, more effective than simple seek

- `src/steering/wander.rs` (~200 lines)
  - Semi-random exploration
  - Uses wander circle with gradually changing angle
  - `WanderBehavior { circle_distance, circle_radius, current_angle }`
  - Tests: produces varied but smooth paths, no extreme turns

**Acceptance:** All behaviors produce correct forces, respect max_force constraint

---

### Phase 4: AI - Behavior Tree (Priority 4)

**Goal:** Fugitive's strategic decision making

**Files to create:**
- `src/ai/behavior_tree/mod.rs` + `node.rs` (~100 lines)
  - `enum NodeStatus { Success, Failure, Running }`
  - `trait BehaviorNode { fn tick(&mut self, ctx) -> NodeStatus; fn reset(&mut self) }`
  - `BTContext<'a> { fugitive, zombies, maze, trace }`
  - `BehaviorTreeTrace` for debug info

- `src/ai/behavior_tree/composites.rs` (~200 lines)
  - **Composite Pattern implementation**
  - `FallbackNode` (Selector): executes children until one succeeds
  - `SequenceNode`: executes children until one fails
  - Both use `Vec<Box<dyn BehaviorNode>>` for uniform interface
  - Tests: fallback returns first success, sequence fails on first failure

- `src/ai/behavior_tree/conditions.rs` (~150 lines)
  - `IsZombieVeryCloseCondition { threshold: f32 }`: checks fuzzy proximity
  - `HasPathCondition`: verifies path exists
  - `AtExitCondition`: checks if at exit node
  - Tests: conditions evaluate correctly

- `src/ai/behavior_tree/actions.rs` (~300 lines)
  - `EvadeAction`: applies Evade steering to nearest zombie
  - `NavigateToExitAction`: runs A*, sets current_path
  - `FollowPathAction`: follows current_path using steering
  - Tests: actions modify fugitive state correctly

**Fugitive BT Structure:**
```
Fallback (root)
├── Sequence (Flee - Priority 1)
│   ├── IsZombieVeryCloseCondition
│   └── EvadeAction
└── Sequence (Navigate - Default)
    ├── NavigateToExitAction (A*)
    └── FollowPathAction
```

**Acceptance:** BT executes correctly, prioritizes flee when zombie very close, navigates otherwise

---

### Phase 5: AI - Finite State Machine (Priority 5)

**Goal:** Zombie's reactive behavior

**Files to create:**
- `src/ai/fsm/mod.rs` + `state.rs` (~100 lines)
  - **State Pattern implementation**
  - `trait State { enter(&mut self, zombie), update(...) -> Option<Box<dyn State>>, exit(...), name() }`
  - `StateMachine { current_state: Box<dyn State> }`
  - `FSMContext<'a> { fugitive, maze }`

- `src/ai/fsm/zombie_states.rs` (~300 lines)
  - `WanderState`: Uses Wander steering, transitions to Pursuit if fugitive visible
  - `PursuitState { last_seen_position }`: Uses Pursuit steering, runs Dijkstra if LOS lost
  - Transition logic:
    - Wander → Pursuit: Fugitive in vision cone
    - Pursuit → Wander: At last_seen_position and fugitive not found
  - Tests: state transitions on correct conditions

**Acceptance:** FSM transitions correctly, zombies wander and pursue appropriately

---

### Phase 6: AI - Fuzzy Logic (Priority 6)

**Goal:** Dynamic speed control for Fugitive

**Files to create:**
- `src/ai/fuzzy/membership.rs` (~150 lines)
  - `FuzzyVariable { name, sets: Vec<FuzzySet> }`
  - `FuzzySet { name, membership_fn: Box<dyn Fn(f32) -> f32> }`
  - `triangular(left, peak, right)` membership function
  - `trapezoidal(...)` membership function
  - Tests: membership functions return correct values

- `src/ai/fuzzy/rules.rs` (~200 lines)
  - `FuzzyRule { antecedent, consequent }`
  - Rule evaluation engine (fuzzification)
  - Tests: rules fire correctly

- `src/ai/fuzzy/defuzzify.rs` (~100 lines)
  - `centroid()` defuzzification method
  - Tests: produces correct crisp output

- `src/ai/fuzzy/mod.rs` (~150 lines)
  - `FuzzySpeedController::new()` configures variables and rules
  - Input variable: "Proximity" → {Far, Medium, Close, VeryClose}
  - Output variable: "Speed" → {Stealth, Normal, Run}
  - Rules:
    - IF Proximity is Far THEN Speed is Stealth
    - IF Proximity is Medium THEN Speed is Normal
    - IF Proximity is Close/VeryClose THEN Speed is Run
  - `evaluate(distance: f32) -> f32` returns speed multiplier
  - Tests: proximity maps to correct speed ranges

**Acceptance:** Fuzzy controller outputs correct speeds for different proximities

---

### Phase 7: Agent Implementation (Priority 7)

**Goal:** Integrate all AI components into agent behavior

**Files to create:**
- `src/agents/mod.rs` (~50 lines)
  - Common agent trait/interface
  - Re-exports

- `src/agents/perception.rs` (~150 lines)
  - `in_vision_cone(zombie_pos, zombie_facing, target_pos, range, angle) -> bool`
  - `line_of_sight(from, to, grid) -> bool`: raycast for walls
  - `nearest_zombie(fugitive, zombies) -> Option<&ZombieAgent>`
  - `distance_between(pos1, pos2) -> f32`
  - Tests: vision cone detection, LOS blocked by walls

- `src/agents/fugitive.rs` (~300 lines)
  - `FugitiveAgent { position, velocity, max_speed, max_force, behavior_tree, fuzzy_controller, target_exit, current_path }`
  - `update(&mut self, zombies, maze) -> DebugInfo`
    1. Get nearest zombie distance
    2. Evaluate fuzzy speed multiplier
    3. Tick behavior tree
    4. Apply steering force from BT action
    5. Update velocity and position
    6. Collect debug info
  - Tests: fugitive flees when zombie close, navigates otherwise

- `src/agents/zombie.rs` (~250 lines)
  - `ZombieAgent { id, position, velocity, max_speed, max_force, vision_range, vision_angle, fsm, wander_state, last_known_fugitive_pos, current_path }`
  - `update(&mut self, fugitive, maze) -> ZombieDebugInfo`
    1. Check if fugitive visible (vision cone + LOS)
    2. Update FSM
    3. Apply steering from current state
    4. Update velocity and position
    5. Collect debug info
  - Tests: zombie wanders/pursues correctly based on visibility

**Acceptance:** Agents behave correctly in isolation, produce full debug info

---

### Phase 8: Game State & Main Loop (Priority 8)

**Goal:** Orchestrate simulation, public API

**Files to create:**
- `src/game_state.rs` (~200 lines)
  - `GameState { maze, tick, fugitive, zombies, status, debug_info }`
  - `enum SimulationStatus { Running, FugitiveEscaped, FugitiveCaught }`
  - `DebugInfo { fugitive_bt_trace, fugitive_path, fugitive_steering_force, fugitive_speed, zombie_states: Vec<ZombieDebugInfo> }`
  - Helper: `check_collision(fugitive, zombies) -> bool`
  - Helper: `is_at_exit(fugitive, maze) -> bool`
  - Tests: status changes on win/lose conditions

- `src/lib.rs` (~100 lines)
  - Public API:
    ```rust
    pub fn create_initial_state(
        maze_width: usize,
        maze_height: usize,
        num_zombies: usize,
    ) -> GameState

    pub fn step(state: GameState) -> GameState
    ```
  - `step()` implementation:
    1. Check if simulation already ended (return state unchanged)
    2. Update fugitive
    3. Update all zombies
    4. Check win/lose conditions
    5. Increment tick
    6. Collect all debug info
    7. Return new GameState
  - Re-export key types (GameState, SimulationStatus, etc.)
  - Tests: full simulation runs, deterministic

**Acceptance:** Public API works, can run multi-step simulation, debug info available

---

### Phase 9: Integration Testing & Polish (Priority 9)

**Goal:** Comprehensive testing, documentation, optimization

**Tests to add:**
- `tests/integration_test.rs`:
  - `test_fugitive_escapes_scenario()`: Small maze, few zombies, fugitive reaches exit
  - `test_fugitive_caught_scenario()`: Many zombies blocking exit, fugitive caught
  - `test_fugitive_flee_activation()`: Zombie approaches, verify BT trace shows Evade
  - `test_zombie_pursuit_activation()`: Fugitive enters vision, verify FSM state change
  - `test_zombie_dijkstra_usage()`: Fugitive goes behind wall, verify pathfinding
  - `test_deterministic_simulation()`: Same initial state produces same results
  - `test_performance_30_steps_per_second()`: Benchmark with large maze (50x50) and 10 zombies

**Documentation:**
- Add rustdoc comments to all public APIs
- Create `examples/simple_simulation.rs`: Demonstrates basic usage
- Create `examples/custom_maze.rs`: Shows how to create custom maze layouts
- Add README section on usage

**Optimization (if needed for 30-60 steps/sec):**
- Profile with `cargo flamegraph`
- Optimize hot paths (likely: A* pathfinding, vision cone checks)
- Consider spatial partitioning if vision checks are slow
- Use `--release` mode for accurate performance testing

**Acceptance:** All tests pass, performance target met, documentation complete

---

## Critical Files Summary

Implementation order by dependency:

1. **Foundation:**
   - `src/types.rs` - All modules depend on this
   - `src/maze/graph.rs` - Environment representation
   - `src/maze/grid.rs` - Spatial queries
   - `src/maze/generator.rs` - Test data creation

2. **Navigation:**
   - `src/pathfinding/heuristics.rs`
   - `src/pathfinding/astar.rs` - Fugitive navigation
   - `src/pathfinding/dijkstra.rs` - Zombie search

3. **Movement:**
   - `src/steering/mod.rs` - Interfaces
   - `src/steering/seek.rs`, `flee.rs` - Basics
   - `src/steering/evade.rs`, `pursuit.rs` - Predictive
   - `src/steering/wander.rs` - Exploration

4. **AI Systems:**
   - `src/ai/behavior_tree/*` - Fugitive decisions
   - `src/ai/fsm/*` - Zombie states
   - `src/ai/fuzzy/*` - Speed control

5. **Agents:**
   - `src/agents/perception.rs` - Sensing
   - `src/agents/fugitive.rs` - Integrates BT + Fuzzy
   - `src/agents/zombie.rs` - Integrates FSM

6. **Game Loop:**
   - `src/game_state.rs` - Orchestration
   - `src/lib.rs` - Public API

---

## Testing Strategy

**Unit tests** (per module):
- Test each component in isolation
- Use mocks for dependencies
- Verify edge cases and error conditions

**Integration tests** (tests/ directory):
- Test agent behaviors in realistic scenarios
- Verify AI decision making with actual game state
- Test full simulation win/lose conditions
- Performance benchmarks

**Property-based tests** (optional, if time):
- Use `proptest` crate
- Verify invariants: steering forces ≤ max_force, paths are connected, etc.

---

## Design Patterns Applied

1. **Composite Pattern** (Behavior Tree):
   - `BehaviorNode` trait with uniform interface
   - Composite nodes contain `Vec<Box<dyn BehaviorNode>>`
   - Allows recursive tree traversal

2. **State Pattern** (FSM):
   - `State` trait with enter/update/exit
   - Each state is a separate struct implementing State
   - Cleaner than switch-case, states are isolated

3. **Strategy Pattern** (Steering/Pathfinding):
   - Algorithms behind traits (SteeringBehavior, Pathfinder)
   - Swappable at runtime
   - Easy to test and extend

---

## Implementation Checklist

### Phase 1: Foundation
- [ ] Create types.rs with Position and Vector2D
- [ ] Implement all vector operations and tests
- [ ] Create maze/graph.rs with WeightedGraph
- [ ] Create maze/grid.rs with Grid2D
- [ ] Create maze/generator.rs with Recursive Backtracker
- [ ] Test maze generation produces valid mazes
- [ ] Update Cargo.toml with dependencies (rand, indexmap, serde)

### Phase 2: Pathfinding
- [ ] Create pathfinding/heuristics.rs with Euclidean
- [ ] Create pathfinding/astar.rs with tests
- [ ] Create pathfinding/dijkstra.rs with tests
- [ ] Update Cargo.toml with priority-queue
- [ ] Verify A* faster than Dijkstra on test graph

### Phase 3: Steering
- [ ] Create steering/mod.rs with traits
- [ ] Implement seek.rs and flee.rs with tests
- [ ] Implement evade.rs with prediction logic
- [ ] Implement pursuit.rs with prediction logic
- [ ] Implement wander.rs with circle state
- [ ] Property test: all forces ≤ max_force

### Phase 4: Behavior Tree
- [ ] Create ai/behavior_tree/node.rs trait
- [ ] Implement composites.rs (Fallback, Sequence)
- [ ] Implement conditions.rs (IsZombieVeryClose, etc.)
- [ ] Implement actions.rs (Evade, Navigate, Follow)
- [ ] Build Fugitive BT structure
- [ ] Test BT execution with mock context

### Phase 5: FSM
- [ ] Create ai/fsm/state.rs trait
- [ ] Implement zombie_states.rs (Wander, Pursuit)
- [ ] Test state transitions
- [ ] Test Wander → Pursuit on visibility
- [ ] Test Pursuit → Wander at destination

### Phase 6: Fuzzy Logic
- [ ] Create fuzzy/membership.rs with triangular/trapezoidal
- [ ] Create fuzzy/rules.rs with evaluation engine
- [ ] Create fuzzy/defuzzify.rs with centroid
- [ ] Implement fuzzy/mod.rs FuzzySpeedController
- [ ] Test proximity → speed mapping

### Phase 7: Agents
- [ ] Create agents/perception.rs (vision cone, LOS)
- [ ] Implement agents/fugitive.rs with BT + Fuzzy integration
- [ ] Implement agents/zombie.rs with FSM integration
- [ ] Test fugitive flee activation
- [ ] Test zombie pursuit activation

### Phase 8: Game State
- [ ] Create game_state.rs with GameState struct
- [ ] Implement status checking (win/lose)
- [ ] Implement debug info collection
- [ ] Create lib.rs with public API
- [ ] Test full simulation runs

### Phase 9: Integration & Polish
- [ ] Write integration tests (escape, caught, behaviors)
- [ ] Performance benchmark (target: 30+ steps/sec)
- [ ] Add rustdoc comments to public APIs
- [ ] Create examples/simple_simulation.rs
- [ ] Create examples/custom_maze.rs
- [ ] Profile and optimize if needed

---

## Success Criteria

- ✅ Library compiles without warnings in release mode
- ✅ All unit tests pass
- ✅ All integration tests pass
- ✅ Performance: 30-60 simulation steps per second (50x50 maze, 10 zombies)
- ✅ Fugitive uses BT for decisions (flee vs navigate)
- ✅ Fugitive speed controlled by fuzzy logic based on zombie proximity
- ✅ Fugitive uses A* to navigate to exit
- ✅ Zombies use FSM (Wander/Pursuit states)
- ✅ Zombies use predictive Pursuit steering
- ✅ Zombies use Dijkstra when LOS lost
- ✅ Full debug info available in GameState
- ✅ Pure functional API: `step(state) -> new_state`
- ✅ Simulation is deterministic (same input → same output)
- ✅ Public API documented with rustdoc
- ✅ Working examples provided

---

## Risk Mitigation

**Risk 1: Performance below 30 steps/sec**
- Mitigation: Profile early (Phase 8), optimize hot paths, use spatial partitioning for vision checks

**Risk 2: BT/FSM complexity causes bugs**
- Mitigation: Extensive unit tests per node/state, integration tests for full behaviors

**Risk 3: Fuzzy logic doesn't produce desired behavior**
- Mitigation: Make membership functions configurable, include fuzzy values in debug info, test with various thresholds

**Risk 4: Agents get stuck or behave unnaturally**
- Mitigation: Add wall avoidance to steering, test edge cases (corners, narrow corridors), use arrival behavior

**Risk 5: Scope too large for timeline**
- Mitigation: Phases 1-8 are core functionality, Phase 9 polish can be reduced if needed

---

## Next Steps After Planning

1. Update Cargo.toml with initial dependencies
2. Start with Phase 1: Create types.rs and maze modules
3. TDD approach: Write tests first, then implementation
4. Commit after each phase completes
5. Continuously verify against success criteria
