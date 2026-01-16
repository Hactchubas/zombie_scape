// Weighted graph implementation for maze representation
//
// Uses adjacency list representation for efficient neighbor queries
// Nodes store data, edges store connections - no circular references

use crate::Vector2D;
use crate::types::{Edge, Node, NodeId, NodeType};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Weighted graph structure using adjacency list representation
///
/// Key design decisions:
/// - HashMap for O(1) node lookups by ID
/// - Adjacency list (HashMap<NodeId, Vec<Edge>>) for efficient neighbor iteration
/// - Nodes and edges stored separately to avoid circular references
/// - Auto-incrementing NodeId generation
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WeightedGraph {
    /// All nodes in the graph, indexed by NodeId
    nodes: HashMap<NodeId, Node>,
    /// Adjacency list: maps each node to its outgoing edges
    edges: HashMap<NodeId, Vec<Edge>>,
    /// Counter for generating unique node IDs
    next_id: usize,
}

impl WeightedGraph {
    /// Create a new empty graph
    pub fn new() -> Self {
        WeightedGraph {
            nodes: HashMap::new(),
            edges: HashMap::new(),
            next_id: 0,
        }
    }

    /// Add a new node to the graph and return its assigned ID
    ///
    /// # Arguments
    /// * `position` - World space position of the node
    /// * `node_type` - Semantic type of the node
    ///
    /// # Returns
    /// The NodeId assigned to the newly created node
    pub fn add_node(&mut self, position: Vector2D, node_type: NodeType) -> NodeId {
        let id = NodeId::new(self.next_id);
        self.next_id += 1;

        let node = Node::new(id, position, node_type);
        self.nodes.insert(id, node);
        self.edges.insert(id, Vec::new()); // Initialize empty edge list

        id
    }

    /// Add a directed edge from one node to another
    ///
    /// # Arguments
    /// * `from` - Source node ID
    /// * `to` - Target node ID
    /// * `weight` - Cost to traverse this edge
    ///
    /// # Panics
    /// Panics if either node ID doesn't exist in the graph
    pub fn add_edge(&mut self, from: NodeId, to: NodeId, weight: f32) {
        assert!(
            self.nodes.contains_key(&from),
            "Source node {:?} not found",
            from
        );
        assert!(
            self.nodes.contains_key(&to),
            "Target node {:?} not found",
            to
        );

        let edge = Edge::new(to, weight);
        self.edges.get_mut(&from).unwrap().push(edge);
    }

    /// Add a bidirectional edge between two nodes
    ///
    /// # Arguments
    /// * `node_a` - First node ID
    /// * `node_b` - Second node ID
    /// * `weight` - Cost to traverse in either direction
    pub fn add_bidirectional_edge(&mut self, node_a: NodeId, node_b: NodeId, weight: f32) {
        self.add_edge(node_a, node_b, weight);
        self.add_edge(node_b, node_a, weight);
    }

    /// Add a bidirectional edge with weight auto-calculated from Euclidean distance
    ///
    /// # Arguments
    /// * `node_a` - First node ID
    /// * `node_b` - Second node ID
    pub fn add_edge_with_distance(&mut self, node_a: NodeId, node_b: NodeId) {
        let weight = self.calculate_distance(node_a, node_b);
        self.add_bidirectional_edge(node_a, node_b, weight);
    }

    /// Calculate Euclidean distance between two nodes
    ///
    /// # Panics
    /// Panics if either node ID doesn't exist
    pub fn calculate_distance(&self, node_a: NodeId, node_b: NodeId) -> f32 {
        let node_a = self.get_node(node_a).expect("Node A not found");
        let node_b = self.get_node(node_b).expect("Node B not found");
        node_a.distance_to(node_b)
    }

    /// Get a node by its ID
    pub fn get_node(&self, id: NodeId) -> Option<&Node> {
        self.nodes.get(&id)
    }

    /// Get all nodes in the graph
    pub fn nodes(&self) -> &HashMap<NodeId, Node> {
        &self.nodes
    }

    /// Get all outgoing edges from a node
    pub fn get_neighbors(&self, id: NodeId) -> Option<&Vec<Edge>> {
        self.edges.get(&id)
    }

    /// Get all edges in the graph (as adjacency list)
    pub fn edges(&self) -> &HashMap<NodeId, Vec<Edge>> {
        &self.edges
    }

    /// Find the nearest node to a given position
    ///
    /// Useful for spatial queries like "which graph node is closest to the agent?"
    ///
    /// # Returns
    /// The NodeId and distance of the closest node, or None if graph is empty
    pub fn node_at_position(&self, position: Vector2D) -> Option<(NodeId, f32)> {
        self.nodes
            .values()
            .map(|node| {
                let dx = node.position().x() - position.x();
                let dy = node.position().y() - position.y();
                let dist = (dx * dx + dy * dy).sqrt();
                (node.id(), dist)
            })
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
    }

    /// Find all nodes within a certain radius of a position
    pub fn nodes_within_radius(&self, position: Vector2D, radius: f32) -> Vec<NodeId> {
        let radius_sq = radius * radius;
        self.nodes
            .values()
            .filter(|node| {
                let dx = node.position().x() - position.x();
                let dy = node.position().y() - position.y();
                (dx * dx + dy * dy) <= radius_sq
            })
            .map(|node| node.id())
            .collect()
    }

    /// Find all nodes of a specific type
    pub fn nodes_of_type(&self, node_type: NodeType) -> Vec<NodeId> {
        self.nodes
            .values()
            .filter(|node| node.node_type() == node_type)
            .map(|node| node.id())
            .collect()
    }

    /// Get the number of nodes in the graph
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Get the total number of edges (counting directed edges)
    pub fn edge_count(&self) -> usize {
        self.edges.values().map(|v| v.len()).sum()
    }

    /// Check if the graph contains a node with the given ID
    pub fn contains_node(&self, id: NodeId) -> bool {
        self.nodes.contains_key(&id)
    }

    /// Check if there's a direct edge from one node to another
    pub fn has_edge(&self, from: NodeId, to: NodeId) -> bool {
        self.edges
            .get(&from)
            .map(|edges| edges.iter().any(|e| e.to == to))
            .unwrap_or(false)
    }

    pub fn remove_node(&mut self, id: &NodeId) -> Option<Node> {
        let node = self.nodes.remove(id);
        self.edges.remove(id);

        // Remove incoming edges
        for edges in self.edges.values_mut() {
            edges.retain(|e| e.to != *id);
        }

        node
    }

    /// Get a reference to the start node in the graph
    ///
    /// Finds and returns the node marked as the starting position for the fugitive agent.
    ///
    /// # Returns
    /// Reference to the start node
    ///
    /// # Panics
    /// Panics if the graph doesn't contain a start node (which should never happen
    /// with properly generated mazes)
    pub fn start_node(&self) -> &Node {
        self.nodes()
            .values()
            .find(|n| n.node_type() == NodeType::Start)
            .expect("The graph must always have a start node")
    }

    /// Get a reference to the exit node in the graph
    ///
    /// Finds and returns the node marked as the exit/goal position.
    ///
    /// # Returns
    /// Reference to the exit node
    ///
    /// # Panics
    /// Panics if the graph doesn't contain an exit node (which should never happen
    /// with properly generated mazes)
    pub fn exit_node(&self) -> &Node {
        self.nodes()
            .values()
            .find(|n| n.node_type() == NodeType::Exit)
            .expect("The graph must always have an exit node")
    }
}

impl Default for WeightedGraph {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_empty_graph() {
        let graph = WeightedGraph::new();
        assert_eq!(graph.node_count(), 0);
        assert_eq!(graph.edge_count(), 0);
    }

    #[test]
    fn test_add_nodes() {
        let mut graph = WeightedGraph::new();

        let id1 = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        let id2 = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);

        assert_eq!(graph.node_count(), 2);
        assert!(graph.contains_node(id1));
        assert!(graph.contains_node(id2));
    }

    #[test]
    fn test_add_directed_edge() {
        let mut graph = WeightedGraph::new();

        let id1 = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        let id2 = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);

        graph.add_edge(id1, id2, 10.0);

        assert_eq!(graph.edge_count(), 1);
        assert!(graph.has_edge(id1, id2));
        assert!(!graph.has_edge(id2, id1)); // Not bidirectional
    }

    #[test]
    fn test_add_bidirectional_edge() {
        let mut graph = WeightedGraph::new();

        let id1 = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        let id2 = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);

        graph.add_bidirectional_edge(id1, id2, 10.0);

        assert_eq!(graph.edge_count(), 2);
        assert!(graph.has_edge(id1, id2));
        assert!(graph.has_edge(id2, id1));
    }

    #[test]
    fn test_add_edge_with_distance() {
        let mut graph = WeightedGraph::new();

        let id1 = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        let id2 = graph.add_node(Vector2D::from_coords(3.0, 4.0), NodeType::Corridor);

        graph.add_edge_with_distance(id1, id2);

        let neighbors = graph.get_neighbors(id1).unwrap();
        assert_eq!(neighbors[0].weight, 5.0); // 3-4-5 triangle
    }

    #[test]
    fn test_get_neighbors() {
        let mut graph = WeightedGraph::new();

        let id1 = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        let id2 = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);
        let id3 = graph.add_node(Vector2D::from_coords(20.0, 0.0), NodeType::Exit);

        graph.add_edge(id1, id2, 10.0);
        graph.add_edge(id1, id3, 20.0);

        let neighbors = graph.get_neighbors(id1).unwrap();
        assert_eq!(neighbors.len(), 2);
    }

    #[test]
    fn test_node_at_position() {
        let mut graph = WeightedGraph::new();

        let id1 = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        let _id2 = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);

        let (nearest_id, distance) = graph
            .node_at_position(Vector2D::from_coords(1.0, 0.0))
            .unwrap();

        assert_eq!(nearest_id, id1);
        assert_eq!(distance, 1.0);
    }

    #[test]
    fn test_nodes_within_radius() {
        let mut graph = WeightedGraph::new();

        let id1 = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        let id2 = graph.add_node(Vector2D::from_coords(5.0, 0.0), NodeType::Corridor);
        let id3 = graph.add_node(Vector2D::from_coords(20.0, 0.0), NodeType::Exit);

        let nearby = graph.nodes_within_radius(Vector2D::from_coords(0.0, 0.0), 10.0);

        assert_eq!(nearby.len(), 2);
        assert!(nearby.contains(&id1));
        assert!(nearby.contains(&id2));
        assert!(!nearby.contains(&id3));
    }

    #[test]
    fn test_nodes_of_type() {
        let mut graph = WeightedGraph::new();

        graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);
        let exit_id = graph.add_node(Vector2D::from_coords(20.0, 0.0), NodeType::Exit);

        let exits = graph.nodes_of_type(NodeType::Exit);

        assert_eq!(exits.len(), 1);
        assert_eq!(exits[0], exit_id);
    }

    #[test]
    fn test_graph_traversal() {
        // Build a simple path graph: 1 -> 2 -> 3
        let mut graph = WeightedGraph::new();

        let id1 = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        let id2 = graph.add_node(Vector2D::from_coords(10.0, 0.0), NodeType::Corridor);
        let id3 = graph.add_node(Vector2D::from_coords(20.0, 0.0), NodeType::Exit);

        graph.add_bidirectional_edge(id1, id2, 10.0);
        graph.add_bidirectional_edge(id2, id3, 10.0);

        // Traverse from id1 to id3
        let neighbors_1 = graph.get_neighbors(id1).unwrap();
        assert_eq!(neighbors_1.len(), 1);
        assert_eq!(neighbors_1[0].to, id2);

        let neighbors_2 = graph.get_neighbors(id2).unwrap();
        assert_eq!(neighbors_2.len(), 2); // Connected to both id1 and id3
    }

    #[test]
    #[should_panic(expected = "Source node")]
    fn test_add_edge_invalid_source() {
        let mut graph = WeightedGraph::new();
        let id = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);

        // Try to add edge from non-existent node
        graph.add_edge(NodeId::new(999), id, 10.0);
    }

    #[test]
    #[should_panic(expected = "Target node")]
    fn test_add_edge_invalid_target() {
        let mut graph = WeightedGraph::new();
        let id = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);

        // Try to add edge to non-existent node
        graph.add_edge(id, NodeId::new(999), 10.0);
    }

    #[test]
    fn test_start_node() {
        let mut graph = WeightedGraph::new();

        // Add various node types
        graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        let start_id = graph.add_node(Vector2D::from_coords(5.0, 5.0), NodeType::Start);
        graph.add_node(Vector2D::from_coords(10.0, 10.0), NodeType::Exit);

        let start = graph.start_node();

        assert_eq!(start.id(), start_id);
        assert_eq!(start.node_type(), NodeType::Start);
        assert_eq!(start.position(), Vector2D::from_coords(5.0, 5.0));
    }

    #[test]
    fn test_exit_node() {
        let mut graph = WeightedGraph::new();

        // Add various node types
        graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Start);
        graph.add_node(Vector2D::from_coords(5.0, 5.0), NodeType::Corridor);
        let exit_id = graph.add_node(Vector2D::from_coords(10.0, 10.0), NodeType::Exit);

        let exit = graph.exit_node();

        assert_eq!(exit.id(), exit_id);
        assert_eq!(exit.node_type(), NodeType::Exit);
        assert_eq!(exit.position(), Vector2D::from_coords(10.0, 10.0));
    }

    #[test]
    #[should_panic(expected = "must always have a start node")]
    fn test_start_node_missing() {
        let mut graph = WeightedGraph::new();

        // Add nodes but no Start node
        graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Intersection);
        graph.add_node(Vector2D::from_coords(10.0, 10.0), NodeType::Exit);

        // Should panic because there's no start node
        graph.start_node();
    }

    #[test]
    #[should_panic(expected = "must always have an exit node")]
    fn test_exit_node_missing() {
        let mut graph = WeightedGraph::new();

        // Add nodes but no Exit node
        graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Start);
        graph.add_node(Vector2D::from_coords(5.0, 5.0), NodeType::Corridor);

        // Should panic because there's no exit node
        graph.exit_node();
    }

    #[test]
    fn test_start_and_exit_in_same_graph() {
        let mut graph = WeightedGraph::new();

        let start_id = graph.add_node(Vector2D::from_coords(0.0, 0.0), NodeType::Start);
        graph.add_node(Vector2D::from_coords(5.0, 5.0), NodeType::Corridor);
        let exit_id = graph.add_node(Vector2D::from_coords(10.0, 10.0), NodeType::Exit);

        let start = graph.start_node();
        let exit = graph.exit_node();

        assert_eq!(start.id(), start_id);
        assert_eq!(exit.id(), exit_id);
        assert_ne!(start.id(), exit.id());
    }
}
