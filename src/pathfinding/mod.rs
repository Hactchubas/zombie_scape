//! Pathfinding algorithms for maze navigation
//!
//! This module provides pathfinding implementations for AI agents to navigate
//! the maze graph. Currently implements Dijkstra's algorithm, with A* planned
//! for future releases.
//!
//! # Overview
//!
//! - **Dijkstra's Algorithm**: Guarantees shortest path, used by zombie agents
//!   when they lose line of sight to the fugitive
//! - **A* Algorithm** (planned): Heuristic-based pathfinding for more efficient
//!   goal-directed search, will be used by the fugitive agent
//!
//! # Usage
//!
//! ```rust,ignore
//! use zombie_scape::pathfinding::PathFinder;
//! use zombie_scape::WeightedGraph;
//!
//! let graph = WeightedGraph::new();
//! // ... populate graph with nodes and edges ...
//!
//! let pathfinder = PathFinder::new(&graph);
//! if let Some(path) = pathfinder.dijkstra(start_id, goal_id) {
//!     println!("Found path with {} nodes and cost {}", path.nodes.len(), path.cost);
//! }
//! ```

use core::f32;
use std::{
    cmp::Ordering,
    collections::{BinaryHeap, HashMap},
};

use crate::{NodeId, WeightedGraph};

/// Represents a path through the graph from start to goal
///
/// Contains the sequence of nodes to traverse and the total cost
/// of following this path.
pub struct Path {
    /// Ordered sequence of node IDs from start to goal (inclusive)
    pub nodes: Vec<NodeId>,
    /// Total accumulated cost of traversing all edges in the path
    pub cost: f32,
}

/// Pathfinding algorithms for navigating graphs
///
/// Holds a reference to a graph and provides pathfinding methods
/// like Dijkstra's algorithm. Future implementations will include A*.
///
/// # Lifetimes
/// - `'graph_life`: The pathfinder borrows the graph immutably for its entire lifetime
pub struct PathFinder<'graph_life> {
    /// Immutable reference to the graph to search
    graph: &'graph_life WeightedGraph,
}

impl<'a> PathFinder<'a> {
    /// Create a new PathFinder for the given graph
    ///
    /// # Arguments
    /// * `graph` - Reference to the weighted graph to perform pathfinding on
    ///
    /// # Returns
    /// A new PathFinder instance bound to the provided graph
    pub fn new(graph: &'a WeightedGraph) -> Self {
        Self { graph }
    }

    /// Find the shortest path from start to goal using Dijkstra's algorithm
    ///
    /// Dijkstra's algorithm guarantees the shortest path by exploring nodes
    /// in order of their distance from the start. It maintains a priority queue
    /// and updates distances when shorter paths are discovered.
    ///
    /// # Arguments
    /// * `start` - Starting node ID
    /// * `goal` - Target node ID
    ///
    /// # Returns
    /// - `Some(Path)` containing the sequence of nodes and total cost if a path exists
    /// - `None` if no path exists or if start/goal nodes are invalid
    ///
    /// # Algorithm Details
    /// 1. Initialize all distances to infinity except start (distance = 0)
    /// 2. Use a min-heap to always process the node with smallest known distance
    /// 3. For each node, examine all neighbors and update their distances if we found a shorter path
    /// 4. Track previous nodes to reconstruct the path when goal is reached
    /// 5. Return early when goal is reached (optimization over full Dijkstra)
    ///
    /// # Complexity
    /// - Time: O((V + E) log V) where V = nodes, E = edges
    /// - Space: O(V) for distance and previous maps
    pub fn dijkstra(&self, start: NodeId, goal: NodeId) -> Option<Path> {
        let graph = &self.graph;
        if !graph.contains_node(start) || !graph.contains_node(goal) {
            return None;
        }

        let mut distances: HashMap<NodeId, f32> = HashMap::new();
        let mut previous: HashMap<NodeId, NodeId> = HashMap::new();

        for node in graph.nodes().keys() {
            distances.insert(*node, f32::INFINITY);
        }
        distances.insert(start, 0.0);

        let mut heap = BinaryHeap::new();
        heap.push(State {
            cost: 0.0,
            position: start,
        });

        while let Some(State { cost, position }) = heap.pop() {
            // Found shortest path to goal
            if position == goal {
                return Some(self.reconstruct_path(start, goal, &previous, cost));
            }
            // Skip outdated heap entries (we may have added this node multiple times)
            if cost > distances[&position] {
                continue;
            }

            if let Some(edges) = graph.edges().get(&position) {
                for edge in edges {
                    let next = edge.to;
                    let next_cost = cost + edge.weight;

                    if next_cost < *distances.get(&next).unwrap_or(&f32::INFINITY) {
                        distances.insert(next, next_cost);
                        previous.insert(next, position);

                        heap.push(State {
                            cost: next_cost,
                            position: next,
                        });
                    }
                }
            }
        }

        None
    }

    /// Reconstruct the path by backtracking through the previous node map
    ///
    /// Starts from the goal and follows the chain of previous nodes back to start,
    /// then reverses the sequence to get start-to-goal order.
    ///
    /// # Arguments
    /// * `start` - Starting node ID
    /// * `goal` - Goal node ID that was reached
    /// * `previous` - Map of each node to its predecessor in the shortest path
    /// * `cost` - Total accumulated cost of the path
    ///
    /// # Returns
    /// A Path containing the ordered sequence of nodes and the total cost
    fn reconstruct_path(
        &self,
        start: NodeId,
        goal: NodeId,
        previous: &HashMap<NodeId, NodeId>,
        cost: f32,
    ) -> Path {
        let mut path = Vec::new();
        let mut current = goal;

        path.push(current);
        while current != start {
            current = previous[&current];
            path.push(current);
        }

        path.reverse();
        Path { nodes: path, cost }
    }
}

/// Internal state for Dijkstra's priority queue
///
/// Represents a node and its current known distance from the start.
/// Used in the min-heap to process nodes in order of increasing distance.
#[derive(Copy, Clone, Debug)]
struct State {
    /// Current known cost to reach this node from start
    cost: f32,
    /// The node ID this state represents
    position: NodeId,
}

// Trait implementations for State to work with BinaryHeap as a min-heap

impl Eq for State {}

impl PartialEq for State {
    fn eq(&self, other: &Self) -> bool {
        self.cost == other.cost && self.position == other.position
    }
}

impl Ord for State {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse ordering to create min-heap (BinaryHeap is max-heap by default)
        // Lower cost = higher priority
        other
            .cost
            .partial_cmp(&self.cost)
            .unwrap_or(Ordering::Equal)
    }
}

impl PartialOrd for State {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
