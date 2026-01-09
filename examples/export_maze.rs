// Example: Generate a maze and export as JSON for visualization
//
// Usage:
//   cargo run --example export_maze > maze.json
//   cargo run --example export_maze -- --width 20 --height 20 --seed 12345 > maze.json

use serde::{Serialize, Deserialize};
use zombie_scape::{RecursiveBacktracker, MazeGenerator, NodeType};

#[derive(Serialize, Deserialize)]
struct MazeExport {
    metadata: MazeMetadata,
    grid: GridData,
    graph: GraphData,
}

#[derive(Serialize, Deserialize)]
struct MazeMetadata {
    width: usize,
    height: usize,
    cell_size: f32,
    seed: Option<u64>,
    node_count: usize,
    edge_count: usize,
}

#[derive(Serialize, Deserialize)]
struct GridData {
    width: usize,
    height: usize,
    cell_size: f32,
    cells: Vec<Vec<String>>, // "wall" or "walkable"
}

#[derive(Serialize, Deserialize)]
struct GraphData {
    nodes: Vec<NodeData>,
    edges: Vec<EdgeData>,
}

#[derive(Serialize, Deserialize)]
struct NodeData {
    id: usize,
    x: f32,
    y: f32,
    node_type: String,
}

#[derive(Serialize, Deserialize)]
struct EdgeData {
    from: usize,
    to: usize,
    weight: f32,
}

fn main() {
    // Parse command line arguments
    let args: Vec<String> = std::env::args().collect();
    let mut width = 15;
    let mut height = 15;
    let mut seed: Option<u64> = Some(42);

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--width" | "-w" => {
                if i + 1 < args.len() {
                    width = args[i + 1].parse().expect("Invalid width");
                    i += 2;
                } else {
                    eprintln!("Missing value for --width");
                    std::process::exit(1);
                }
            }
            "--height" | "-h" => {
                if i + 1 < args.len() {
                    height = args[i + 1].parse().expect("Invalid height");
                    i += 2;
                } else {
                    eprintln!("Missing value for --height");
                    std::process::exit(1);
                }
            }
            "--seed" | "-s" => {
                if i + 1 < args.len() {
                    seed = Some(args[i + 1].parse().expect("Invalid seed"));
                    i += 2;
                } else {
                    eprintln!("Missing value for --seed");
                    std::process::exit(1);
                }
            }
            "--random" => {
                seed = None;
                i += 1;
            }
            _ => {
                eprintln!("Unknown argument: {}", args[i]);
                std::process::exit(1);
            }
        }
    }

    // Generate maze
    let mut generator = if let Some(s) = seed {
        RecursiveBacktracker::new_seeded(width, height, 1.0, s)
    } else {
        RecursiveBacktracker::new(width, height, 1.0)
    };

    let (grid, graph) = generator.generate();

    // Convert grid to exportable format
    let mut cells = Vec::new();
    for y in 0..grid.height() {
        let mut row = Vec::new();
        for x in 0..grid.width() {
            let cell_type = match grid.get_cell(x, y) {
                Some(zombie_scape::CellType::Wall) => "wall",
                Some(zombie_scape::CellType::Walkable) => "walkable",
                None => "wall",
            };
            row.push(cell_type.to_string());
        }
        cells.push(row);
    }

    let grid_data = GridData {
        width: grid.width(),
        height: grid.height(),
        cell_size: grid.cell_size(),
        cells,
    };

    // Convert graph to exportable format
    let mut nodes = Vec::new();
    for (node_id, node) in graph.nodes() {
        let node_type_str = match node.node_type() {
            NodeType::Intersection => "intersection",
            NodeType::Corridor => "corridor",
            NodeType::Exit => "exit",
            NodeType::DeadEnd => "deadend",
            NodeType::Start => "start",
        };

        nodes.push(NodeData {
            id: node_id.as_usize(),
            x: node.position().x(),
            y: node.position().y(),
            node_type: node_type_str.to_string(),
        });
    }

    let mut edges = Vec::new();
    for (from_id, edge_list) in graph.edges() {
        for edge in edge_list {
            edges.push(EdgeData {
                from: from_id.as_usize(),
                to: edge.to.as_usize(),
                weight: edge.weight,
            });
        }
    }

    let graph_data = GraphData { nodes, edges };

    // Create export structure
    let export = MazeExport {
        metadata: MazeMetadata {
            width,
            height,
            cell_size: 1.0,
            seed,
            node_count: graph.node_count(),
            edge_count: graph.edge_count(),
        },
        grid: grid_data,
        graph: graph_data,
    };

    // Output as pretty JSON
    let json = serde_json::to_string_pretty(&export).expect("Failed to serialize maze");
    println!("{}", json);

}
