// Example: Generate a maze and export as JSON for visualization
//
// Usage:
//   cargo run --example export_maze > maze.json
//   cargo run --example export_maze -- --width 20 --height 20 --seed 12345 > maze.json
//   cargo run --example export_maze -- --type braided --loop-probability 0.3 > maze.json


use serde::{Deserialize, Serialize};
use zombie_scape::{
    MazeGenerator, Node, RecursiveBacktracker, maze::BraidedMazeGenerator, pathfinding::PathFinder,
};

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

#[derive(Clone, Serialize, Deserialize)]
struct NodeData {
    id: usize,
    x: f32,
    y: f32,
    node_type: String,
}

impl From<&Node> for NodeData {
    /// Convert a graph Node to exportable NodeData format
    ///
    /// Extracts node properties and converts them to a serializable format
    /// suitable for JSON export and visualization.
    fn from(node: &Node) -> Self {
        let id = node.id().as_usize();

        let pos_vec = node.position();
        let x = pos_vec.x;
        let y = pos_vec.y;

        let node_type: String = node.node_type().into();

        NodeData {
            id,
            x,
            y,
            node_type,
        }
    }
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
    let mut maze_type = "perfect".to_string();
    let mut loop_probability = 0.3;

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
            "--type" | "-t" => {
                if i + 1 < args.len() {
                    maze_type = args[i + 1].clone();
                    if maze_type != "perfect" && maze_type != "braided" {
                        eprintln!("Invalid maze type. Use 'perfect' or 'braided'");
                        std::process::exit(1);
                    }
                    i += 2;
                } else {
                    eprintln!("Missing value for --type");
                    std::process::exit(1);
                }
            }
            "--loop-probability" | "-l" => {
                if i + 1 < args.len() {
                    loop_probability = args[i + 1].parse().expect("Invalid loop probability");
                    if !(0.0..=1.0).contains(&loop_probability) {
                        eprintln!("Loop probability must be between 0.0 and 1.0");
                        std::process::exit(1);
                    }
                    i += 2;
                } else {
                    eprintln!("Missing value for --loop-probability");
                    std::process::exit(1);
                }
            }
            "--random" => {
                seed = None;
                i += 1;
            }
            _ => {
                eprintln!("Unknown argument: {}", args[i]);
                eprintln!("\nUsage:");
                eprintln!("  --width, -w <num>              Maze width (default: 15)");
                eprintln!("  --height, -h <num>             Maze height (default: 15)");
                eprintln!("  --seed, -s <num>               Random seed (default: 42)");
                eprintln!("  --type, -t <perfect|braided>   Maze type (default: perfect)");
                eprintln!(
                    "  --loop-probability, -l <0-1>   Loop density for braided mazes (default: 0.3)"
                );
                eprintln!("  --random                       Use random seed");
                std::process::exit(1);
            }
        }
    }

    // Generate maze based on type
    let (grid, graph) = match maze_type.as_str() {
        "perfect" => {
            let mut generator: Box<dyn MazeGenerator> = if let Some(s) = seed {
                Box::new(RecursiveBacktracker::new_seeded(width, height, 1.0, s))
            } else {
                Box::new(RecursiveBacktracker::new(width, height, 1.0))
            };
            generator.generate()
        }
        "braided" => {
            let mut generator: Box<dyn MazeGenerator> = if let Some(s) = seed {
                Box::new(BraidedMazeGenerator::new_seeded(
                    width,
                    height,
                    1.0,
                    loop_probability,
                    s,
                ))
            } else {
                Box::new(BraidedMazeGenerator::new(
                    width,
                    height,
                    1.0,
                    loop_probability,
                ))
            };
            generator.generate()
        }
        _ => unreachable!(),
    };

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
    let mut nodes: Vec<NodeData> = graph.nodes().values().map(|node| node.into()).collect();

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

    // Calculate shortest path from start to exit using Dijkstra's algorithm
    // This demonstrates the pathfinding functionality and marks path nodes
    // for visualization in the viewer
    let path_finder = PathFinder::new(&graph);
    let start_node = graph.start_node().id();
    let exit_node = graph.exit_node().id();

    if let Some(path) = path_finder.dijkstra(start_node, exit_node) {
        // Mark all nodes along the computed path (except start and exit)
        // so they can be visualized differently in the viewer
        nodes.iter_mut().for_each(|grid_node| {
            if grid_node.node_type != "start" && grid_node.node_type != "exit" && path.nodes.iter().any(|path_node| path_node.as_usize() == grid_node.id) {
                grid_node.node_type = "path".to_string();
            }
        });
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
