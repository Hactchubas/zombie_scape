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
//! ```rust, ignore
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{NodeType, Vector2D, WeightedGraph};

    /// Helper function to create a simple linear graph: A -> B -> C
    fn create_linear_graph() -> (WeightedGraph, NodeId, NodeId, NodeId) {
        let mut graph = WeightedGraph::new();
        let a = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Start);
        let b = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);
        let c = graph.add_node(Vector2D::from_coords(20.0, 0.0), NodeType::Exit);

        graph.add_bidirectional_edge(a, b, 10.0);
        graph.add_bidirectional_edge(b, c, 10.0);

        (graph, a, b, c)
    }

    /// Helper function to create a graph with multiple paths
    /// Creates a diamond shape:
    ///     B(cost 5)
    ///    / \
    ///   A   D
    ///    \ /
    ///     C(cost 15)
    fn create_diamond_graph() -> (WeightedGraph, NodeId, NodeId, NodeId, NodeId) {
        let mut graph = WeightedGraph::new();
        let a = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Start);
        let b = graph.add_node(Vector2D::from_coords(5.0, 5.0), NodeType::Corridor);
        let c = graph.add_node(Vector2D::from_coords(5.0, -5.0), NodeType::Corridor);
        let d = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Exit);

        // Upper path (A -> B -> D) has total cost 10
        graph.add_bidirectional_edge(a, b, 5.0);
        graph.add_bidirectional_edge(b, d, 5.0);

        // Lower path (A -> C -> D) has total cost 30
        graph.add_bidirectional_edge(a, c, 15.0);
        graph.add_bidirectional_edge(c, d, 15.0);

        (graph, a, b, c, d)
    }

    #[test]
    fn test_pathfinder_creation() {
        let graph = WeightedGraph::new();
        let pathfinder = PathFinder::new(&graph);
        // Just verify it compiles and creates successfully
        assert_eq!(pathfinder.graph.node_count(), 0);
    }

    #[test]
    fn test_dijkstra_simple_path() {
        let (graph, a, _b, c) = create_linear_graph();
        let pathfinder = PathFinder::new(&graph);

        let path = pathfinder.dijkstra(a, c).expect("Path should exist");

        assert_eq!(path.nodes.len(), 3); // A -> B -> C
        assert_eq!(path.nodes[0], a);
        assert_eq!(path.nodes[2], c);
        assert_eq!(path.cost, 20.0); // 10 + 10
    }

    #[test]
    fn test_dijkstra_single_step() {
        let (graph, a, b, _c) = create_linear_graph();
        let pathfinder = PathFinder::new(&graph);

        let path = pathfinder.dijkstra(a, b).expect("Path should exist");

        assert_eq!(path.nodes.len(), 2); // A -> B
        assert_eq!(path.nodes[0], a);
        assert_eq!(path.nodes[1], b);
        assert_eq!(path.cost, 10.0);
    }

    #[test]
    fn test_dijkstra_same_node() {
        let (graph, a, _b, _c) = create_linear_graph();
        let pathfinder = PathFinder::new(&graph);

        let path = pathfinder.dijkstra(a, a).expect("Path should exist");

        assert_eq!(path.nodes.len(), 1); // Just A
        assert_eq!(path.nodes[0], a);
        assert_eq!(path.cost, 0.0);
    }

    #[test]
    fn test_dijkstra_chooses_shortest_path() {
        let (graph, a, b, c, d) = create_diamond_graph();
        let pathfinder = PathFinder::new(&graph);

        let path = pathfinder.dijkstra(a, d).expect("Path should exist");

        // Should take upper path (A -> B -> D) with cost 10, not lower path with cost 30
        assert_eq!(path.cost, 10.0);
        assert_eq!(path.nodes.len(), 3);
        assert_eq!(path.nodes[0], a);
        assert_eq!(path.nodes[1], b); // Should go through B, not C
        assert_eq!(path.nodes[2], d);

        // Verify it didn't use the longer path
        assert!(!path.nodes.contains(&c));
    }

    #[test]
    fn test_dijkstra_reverse_path() {
        let (graph, a, _b, c) = create_linear_graph();
        let pathfinder = PathFinder::new(&graph);

        // Test path from C to A (reverse direction)
        let path = pathfinder.dijkstra(c, a).expect("Path should exist");

        assert_eq!(path.nodes.len(), 3); // C -> B -> A
        assert_eq!(path.nodes[0], c);
        assert_eq!(path.nodes[2], a);
        assert_eq!(path.cost, 20.0);
    }

    #[test]
    fn test_dijkstra_no_path_disconnected() {
        let mut graph = WeightedGraph::new();
        let a = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Start);
        let b = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);
        // No edge between A and B - they're disconnected

        let pathfinder = PathFinder::new(&graph);
        let result = pathfinder.dijkstra(a, b);

        assert!(result.is_none(), "Should return None for disconnected nodes");
    }

    #[test]
    fn test_dijkstra_invalid_start_node() {
        let (graph, _a, _b, c) = create_linear_graph();
        let pathfinder = PathFinder::new(&graph);

        let invalid_id = NodeId::new(999);
        let result = pathfinder.dijkstra(invalid_id, c);

        assert!(result.is_none(), "Should return None for invalid start node");
    }

    #[test]
    fn test_dijkstra_invalid_goal_node() {
        let (graph, a, _b, _c) = create_linear_graph();
        let pathfinder = PathFinder::new(&graph);

        let invalid_id = NodeId::new(999);
        let result = pathfinder.dijkstra(a, invalid_id);

        assert!(result.is_none(), "Should return None for invalid goal node");
    }

    #[test]
    fn test_dijkstra_complex_graph() {
        // Create a more complex graph to ensure algorithm handles complexity
        let mut graph = WeightedGraph::new();

        // Create a grid-like structure
        let n1 = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Start);
        let n2 = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);
        let n3 = graph.add_node(Vector2D::from_coords(20.0, 0.0), NodeType::Corridor);
        let n4 = graph.add_node(Vector2D::from_coords(0.0, 10.0), NodeType::Corridor);
        let n5 = graph.add_node(Vector2D::from_coords(10.0, 10.0), NodeType::Corridor);
        let n6 = graph.add_node(Vector2D::from_coords(20.0, 10.0), NodeType::Exit);

        // Connect nodes with various weights
        graph.add_bidirectional_edge(n1, n2, 1.0);
        graph.add_bidirectional_edge(n2, n3, 1.0);
        graph.add_bidirectional_edge(n3, n6, 1.0);
        graph.add_bidirectional_edge(n1, n4, 5.0);
        graph.add_bidirectional_edge(n4, n5, 1.0);
        graph.add_bidirectional_edge(n5, n6, 1.0);
        graph.add_bidirectional_edge(n2, n5, 1.0);

        let pathfinder = PathFinder::new(&graph);
        let path = pathfinder.dijkstra(n1, n6).expect("Path should exist");

        // Optimal path should be n1 -> n2 -> n3 -> n6 with cost 3.0
        assert_eq!(path.cost, 3.0);
        assert_eq!(path.nodes[0], n1);
        assert_eq!(path.nodes[path.nodes.len() - 1], n6);
    }

    #[test]
    fn test_state_ordering_for_min_heap() {
        use std::collections::BinaryHeap;

        let state1 = State { cost: 10.0, position: NodeId::new(0) };
        let state2 = State { cost: 5.0, position: NodeId::new(1) };
        let state3 = State { cost: 15.0, position: NodeId::new(2) };

        let mut heap = BinaryHeap::new();
        heap.push(state1);
        heap.push(state2);
        heap.push(state3);

        // Should pop in order of increasing cost (min-heap behavior)
        let first = heap.pop().unwrap();
        assert_eq!(first.cost, 5.0);

        let second = heap.pop().unwrap();
        assert_eq!(second.cost, 10.0);

        let third = heap.pop().unwrap();
        assert_eq!(third.cost, 15.0);
    }

    #[test]
    fn test_state_equality() {
        let state1 = State { cost: 10.0, position: NodeId::new(5) };
        let state2 = State { cost: 10.0, position: NodeId::new(5) };
        let state3 = State { cost: 10.0, position: NodeId::new(6) };
        let state4 = State { cost: 11.0, position: NodeId::new(5) };

        assert_eq!(state1, state2);
        assert_ne!(state1, state3);
        assert_ne!(state1, state4);
    }

    #[test]
    fn test_path_structure() {
        let nodes = vec![NodeId::new(0), NodeId::new(1), NodeId::new(2)];
        let cost = 42.5;

        let path = Path {
            nodes: nodes.clone(),
            cost,
        };

        assert_eq!(path.nodes, nodes);
        assert_eq!(path.cost, 42.5);
        assert_eq!(path.nodes.len(), 3);
    }

    #[test]
    fn test_dijkstra_with_zero_weight_edges() {
        let mut graph = WeightedGraph::new();
        let a = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Start);
        let b = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);
        let c = graph.add_node(Vector2D::from_coords(20.0, 0.0), NodeType::Exit);

        graph.add_bidirectional_edge(a, b, 0.0);
        graph.add_bidirectional_edge(b, c, 0.0);

        let pathfinder = PathFinder::new(&graph);
        let path = pathfinder.dijkstra(a, c).expect("Path should exist");

        assert_eq!(path.cost, 0.0);
        assert_eq!(path.nodes.len(), 3);
    }
}
