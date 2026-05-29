use three_d::*;
use std::collections::HashMap;

#[derive(Clone, Debug)]
pub struct EdgeLoop {
    pub vertices: Vec<Vec3>,
    pub closed: bool,
}

#[derive(Clone, Debug)]
pub struct Face {
    pub triangle_indices: Vec<usize>,
    pub normal: Vec3,
    pub center: Vec3,
    pub bounds: AxisAlignedBoundingBox,
    pub boundary_loops: Vec<EdgeLoop>,
}

impl Face {
    pub fn new(mesh: &CpuMesh, indices: Vec<usize>) -> Option<Self> {
        if indices.is_empty() { return None; }

        let positions = match &mesh.positions {
            Positions::F32(vec) => vec,
            _ => return None,
        };

        let get_tri = |t: usize| -> (Vec3, Vec3, Vec3) {
            let (i0, i1, i2) = match &mesh.indices {
                Indices::None => (t*3, t*3+1, t*3+2),
                Indices::U8(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                Indices::U16(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                Indices::U32(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
            };
            
            // Safety check
            let p0 = if i0 < positions.len() { positions[i0] } else { vec3(0.0,0.0,0.0) };
            let p1 = if i1 < positions.len() { positions[i1] } else { vec3(0.0,0.0,0.0) };
            let p2 = if i2 < positions.len() { positions[i2] } else { vec3(0.0,0.0,0.0) };
            (p0, p1, p2)
        };

        // 1. Calculate Average Normal & Center
        let mut avg_normal = vec3(0.0, 0.0, 0.0);
        let mut center_acc = vec3(0.0, 0.0, 0.0);
        let mut min = vec3(f32::INFINITY, f32::INFINITY, f32::INFINITY);
        let mut max = vec3(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY);
        let mut vertex_count = 0;

        for &t in &indices {
            let (p0, p1, p2) = get_tri(t);
            let n = (p1 - p0).cross(p2 - p0).normalize();
            avg_normal += n;
            
            center_acc += p0 + p1 + p2;
            vertex_count += 3;
            
            min.x = min.x.min(p0.x).min(p1.x).min(p2.x);
            min.y = min.y.min(p0.y).min(p1.y).min(p2.y);
            min.z = min.z.min(p0.z).min(p1.z).min(p2.z);
            
            max.x = max.x.max(p0.x).max(p1.x).max(p2.x);
            max.y = max.y.max(p0.y).max(p1.y).max(p2.y);
            max.z = max.z.max(p0.z).max(p1.z).max(p2.z);
        }
        
        if vertex_count == 0 { return None; }
        
        let normal = avg_normal.normalize();
        let center = center_acc / (vertex_count as f32);
        let bounds = AxisAlignedBoundingBox::new_with_positions(&[min, max]);

        // 2. Compute Boundary Loops
        let loops = extract_boundary_loops(mesh, &indices, positions);

        Some(Self {
            triangle_indices: indices,
            normal,
            center,
            bounds,
            boundary_loops: loops,
        })
    }
}

/// Helper to unify vertices by position for edge counting
#[derive(PartialEq, Eq, Hash, Copy, Clone, Debug)]
struct Key { x: i64, y: i64, z: i64 }
impl Key {
    fn from(v: Vec3) -> Self {
        const S: f32 = 10000.0; // Precision
        Self { x: (v.x * S) as i64, y: (v.y * S) as i64, z: (v.z * S) as i64 }
    }
}

fn extract_boundary_loops(_mesh: &CpuMesh, indices: &[usize], positions: &[Vec3]) -> Vec<EdgeLoop> {
    // Edge counting
    // Key: Pair of VertexKeys (min, max) -> Count
    // We also need to store "Segment" (Start, End) to chain them later.
    let mut edge_counts: HashMap<(Key, Key), usize> = HashMap::new();
    
    // We need to fetch triangles again
    // Re-implementing index fetch locally to avoid lifetime mess with closure or passing closure
    let get_indices_local = |t: usize, indices_enum: &Indices| -> (usize, usize, usize) {
        match indices_enum {
            Indices::None => (t*3, t*3+1, t*3+2),
            Indices::U8(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
            Indices::U16(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
            Indices::U32(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
        }
    };
    
    // We need mesh indices enum
    let indices_enum = match &_mesh.indices {
         Indices::None => Indices::None, // Should pass ref but Indices is enum not struct
         // Actually we can just access _mesh.indices in loop.
         _ => return Vec::new(), // Todo: support indexed if needed, but we use soup.
    };

    for &t in indices {
        let (i0, i1, i2) = get_indices_local(t, &_mesh.indices);
        let p0 = if i0 < positions.len() { positions[i0] } else { continue };
        let p1 = if i1 < positions.len() { positions[i1] } else { continue };
        let p2 = if i2 < positions.len() { positions[i2] } else { continue };
        
        let k0 = Key::from(p0);
        let k1 = Key::from(p1);
        let k2 = Key::from(p2);
        
        let edges = [
            if k0.x < k1.x || (k0.x == k1.x && k0.y < k1.y) { (k0, k1) } else { (k1, k0) },
            if k1.x < k2.x || (k1.x == k2.x && k1.y < k2.y) { (k1, k2) } else { (k2, k1) },
            if k2.x < k0.x || (k2.x == k0.x && k2.y < k0.y) { (k2, k0) } else { (k0, k2) },
        ];
        
        for e in edges {
            *edge_counts.entry(e).or_insert(0) += 1;
        }
    }
    
    // Filter for edges with count == 1 (Boundary)
    let mut boundary_edges = Vec::new();
    for (edge, count) in edge_counts {
        if count == 1 {
            boundary_edges.push(edge);
        }
    }
    
    if boundary_edges.is_empty() { return Vec::new(); }
    
    // 3. Build Adjacency Graph for Boundary Edges
    let mut graph: HashMap<Key, Vec<Key>> = HashMap::new();
    for (k_a, k_b) in boundary_edges {
        graph.entry(k_a).or_default().push(k_b);
        graph.entry(k_b).or_default().push(k_a);
    }
    
    // 4. Map Keys back to Positions
    let mut key_to_pos: HashMap<Key, Vec3> = HashMap::new();
     for &t in indices {
        let (i0, i1, i2) = get_indices_local(t, &_mesh.indices);
        let p0 = if i0 < positions.len() { positions[i0] } else { continue };
        let p1 = if i1 < positions.len() { positions[i1] } else { continue };
        let p2 = if i2 < positions.len() { positions[i2] } else { continue };
        
        key_to_pos.insert(Key::from(p0), p0);
        key_to_pos.insert(Key::from(p1), p1);
        key_to_pos.insert(Key::from(p2), p2);
    }

    let mut result_loops = Vec::new();

    while !graph.is_empty() {
        // Pick a start node. Prefer degree-1 nodes (ends of open loops)
        let mut start_candidate = *graph.keys().next().unwrap();
        for (k, neighbors) in &graph {
            if neighbors.len() == 1 {
                start_candidate = *k;
                break;
            }
        }
        
        let mut curr = start_candidate;
        let mut path = Vec::new();
        
        if let Some(p) = key_to_pos.get(&curr) {
            path.push(*p);
        }
        
        let mut closed_loop = false;
        
        // Traverse
        loop {
            // 1. Get next node and remove forward edge
            let next = if let Some(neighbors) = graph.get_mut(&curr) {
                 if neighbors.is_empty() {
                     graph.remove(&curr);
                     break; 
                 }
                 neighbors.pop()
            } else {
                None
            };
            
            // 2. Process next node
            if let Some(next_node) = next {
                 // Remove reverse link from next to curr
                 if let Some(n_neighbors) = graph.get_mut(&next_node) {
                     if let Some(pos) = n_neighbors.iter().position(|&x| x == curr) {
                         n_neighbors.remove(pos);
                     }
                 }
                 
                 // If original neighbors list is now empty, remove curr
                 if let Some(neighbors) = graph.get(&curr) {
                     if neighbors.is_empty() {
                         graph.remove(&curr);
                     }
                 }
                 
                 if next_node == start_candidate {
                     closed_loop = true;
                     path.push(key_to_pos[&next_node]);
                     break;
                 }
                 
                 path.push(key_to_pos[&next_node]);
                 curr = next_node;
            } else {
                // Neighbors was empty or curr not found (handled above mostly)
                 graph.remove(&curr);
                 break;
            }
        }
        
        // Clean up empty entries
        graph.retain(|_, v| !v.is_empty());
        
        if path.len() > 1 {
            result_loops.push(EdgeLoop {
                vertices: path,
                closed: closed_loop,
            });
        }
    }
    
    result_loops
}
