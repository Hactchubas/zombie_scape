// Graph node types and structures for the maze representation
//
// Design: Nodes store only data (position, type). Connections are stored
// separately in the WeightedGraph to avoid circular ownership issues.

use crate::Vector2D;
use serde::{Deserialize, Serialize};

/// Type-safe node identifier to prevent mixing up regular numbers with node IDs
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct NodeId(pub usize);

impl NodeId {
    /// Create a new NodeId from a usize
    pub fn new(id: usize) -> Self {
        NodeId(id)
    }

    /// Get the inner usize value
    pub fn as_usize(&self) -> usize {
        self.0
    }
}

impl From<usize> for NodeId {
    fn from(id: usize) -> Self {
        NodeId(id)
    }
}

impl From<NodeId> for usize {
    fn from(id: NodeId) -> Self {
        id.0
    }
}

/// Types of nodes in the maze graph
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum NodeType {
    /// Junction where multiple paths meet (3+ connections)
    Intersection,
    /// Straight path or corner (2 connections)
    Corridor,
    /// Goal location for fugitive
    Exit,
    /// Path with only one connection
    DeadEnd,
    /// Starting position for fugitive agent
    Start,
}

impl From<NodeType> for String {
    /// Convert NodeType to its string representation
    ///
    /// Used for serialization and visualization purposes (e.g., JSON export).
    /// Implementing `From<NodeType>` automatically provides `Into<String>` as well.
    ///
    /// # Returns
    /// A String containing the lowercase name of the node type:
    /// - `Intersection` → "intersection"
    /// - `Corridor` → "corridor"
    /// - `Exit` → "exit"
    /// - `DeadEnd` → "deadend"
    /// - `Start` → "start"
    fn from(val: NodeType) -> Self {
        let node_str = match val {
            NodeType::Intersection => "intersection",
            NodeType::Corridor => "corridor",
            NodeType::Exit => "exit",
            NodeType::DeadEnd => "deadend",
            NodeType::Start => "start",
        };

        node_str.to_string()
    }
}

/// A node in the maze graph
///
/// Stores only data - connections are managed by WeightedGraph
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Node {
    /// Unique identifier for this node
    id: NodeId,
    /// 2D position in world space
    position: Vector2D,
    /// Semantic type of this node
    node_type: NodeType,
}

impl Node {
    /// Create a new node
    pub fn new(id: NodeId, position: Vector2D, node_type: NodeType) -> Self {
        Node {
            id,
            position,
            node_type,
        }
    }

    /// Get the node's unique identifier
    pub fn id(&self) -> NodeId {
        self.id
    }

    /// Get the node's position in world space
    pub fn position(&self) -> Vector2D {
        self.position
    }

    /// Get the node's type
    pub fn node_type(&self) -> NodeType {
        self.node_type
    }

    /// Calculate Euclidean distance to another node
    pub fn distance_to(&self, other: &Node) -> f32 {
        let dx = self.position.x() - other.position.x();
        let dy = self.position.y() - other.position.y();
        (dx * dx + dy * dy).sqrt()
    }

    /// Calculate Manhattan distance to another node (for heuristics)
    pub fn manhattan_distance_to(&self, other: &Node) -> f32 {
        let dx = (self.position.x() - other.position.x()).abs();
        let dy = (self.position.y() - other.position.y()).abs();
        dx + dy
    }
}

/// A weighted edge connecting two nodes
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Edge {
    /// Target node this edge points to
    pub to: NodeId,
    /// Cost to traverse this edge (typically distance, but can be modified)
    pub weight: f32,
}

impl Edge {
    /// Create a new edge
    pub fn new(to: NodeId, weight: f32) -> Self {
        Edge { to, weight }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_node_id_creation() {
        let id1 = NodeId::new(5);
        let id2 = NodeId::from(5);
        assert_eq!(id1, id2);
        assert_eq!(id1.as_usize(), 5);
    }

    #[test]
    fn test_node_creation() {
        let id = NodeId::new(0);
        let pos = Vector2D::from_coords(10.0, 20.0);
        let node = Node::new(id, pos, NodeType::Intersection);

        assert_eq!(node.id(), id);
        assert_eq!(node.position(), pos);
        assert_eq!(node.node_type(), NodeType::Intersection);
    }

    #[test]
    fn test_node_distance_calculation() {
        let node1 = Node::new(
            NodeId::new(0),
            Vector2D::from_coords(0.0, 0.0),
            NodeType::Intersection,
        );
        let node2 = Node::new(
            NodeId::new(1),
            Vector2D::from_coords(3.0, 4.0),
            NodeType::Corridor,
        );

        assert_eq!(node1.distance_to(&node2), 5.0);
        assert_eq!(node1.manhattan_distance_to(&node2), 7.0);
    }

    #[test]
    fn test_edge_creation() {
        let edge = Edge::new(NodeId::new(5), 10.5);
        assert_eq!(edge.to, NodeId::new(5));
        assert_eq!(edge.weight, 10.5);
    }

    #[test]
    fn test_node_types() {
        // Verify all node types can be created
        let types = vec![
            NodeType::Intersection,
            NodeType::Corridor,
            NodeType::Exit,
            NodeType::DeadEnd,
        ];

        for (i, node_type) in types.into_iter().enumerate() {
            let node = Node::new(
                NodeId::new(i),
                Vector2D::from_coords(0.0, 0.0),
                node_type,
            );
            assert_eq!(node.node_type(), node_type);
        }
    }

    #[test]
    fn test_nodetype_to_string_conversion() {
        // Test From<NodeType> for String implementation
        let intersection: String = NodeType::Intersection.into();
        assert_eq!(intersection, "intersection");

        let corridor: String = NodeType::Corridor.into();
        assert_eq!(corridor, "corridor");

        let exit: String = NodeType::Exit.into();
        assert_eq!(exit, "exit");

        let deadend: String = NodeType::DeadEnd.into();
        assert_eq!(deadend, "deadend");

        let start: String = NodeType::Start.into();
        assert_eq!(start, "start");
    }

    #[test]
    fn test_nodetype_string_conversion_all_lowercase() {
        // Ensure all conversions produce lowercase strings
        let all_types = vec![
            NodeType::Intersection,
            NodeType::Corridor,
            NodeType::Exit,
            NodeType::DeadEnd,
            NodeType::Start,
        ];

        for node_type in all_types {
            let string_repr: String = node_type.into();
            assert_eq!(
                string_repr,
                string_repr.to_lowercase(),
                "NodeType string representation should be lowercase"
            );
        }
    }

    #[test]
    fn test_nodetype_string_conversion_from_trait() {
        // Test using String::from() syntax (uses the From trait)
        assert_eq!(String::from(NodeType::Intersection), "intersection");
        assert_eq!(String::from(NodeType::Corridor), "corridor");
        assert_eq!(String::from(NodeType::Exit), "exit");
        assert_eq!(String::from(NodeType::DeadEnd), "deadend");
        assert_eq!(String::from(NodeType::Start), "start");
    }
}
