use three_d::*;
use std::collections::{HashSet, VecDeque};

/// Stores the topological connectivity of a mesh to enable efficient graph traversals
/// (like selecting all triangles in a coplanar face).
#[derive(Clone, Debug)]
pub struct MeshTopology {
    /// Adjacency map: Vertex Index -> List of Triangle Indices that share it
    pub vertex_to_triangles: Vec<Vec<usize>>,
    /// Maps Raw Vertex Index -> Canonical Vertex Index (First index at this position)
    pub remap: Vec<usize>,
    pub empty: bool,
}

impl MeshTopology {
    /// Computes topology from a CPU Mesh.
    /// Handles both indexed meshes and triangle soups (by unifying vertices based on position).
    pub fn new(mesh: &CpuMesh) -> Self {
        use std::collections::HashMap;

        let positions = match &mesh.positions {
            Positions::F32(vec) => vec,
            _ => return Self { vertex_to_triangles: Vec::new(), remap: Vec::new(), empty: true },
        };

        // Helper key for vertex identification
        #[derive(PartialEq, Eq, Hash, Copy, Clone)]
        struct Key { x: i64, y: i64, z: i64 }
        impl Key {
            fn from(v: Vec3) -> Self {
                const S: f32 = 10000.0;
                Self { x: (v.x * S) as i64, y: (v.y * S) as i64, z: (v.z * S) as i64 }
            }
        }

        let triangle_count = match &mesh.indices {
            Indices::None => positions.len() / 3,
            Indices::U8(v) => v.len() / 3,
            Indices::U16(v) => v.len() / 3,
            Indices::U32(v) => v.len() / 3,
        };

        if triangle_count == 0 {
             return Self { vertex_to_triangles: Vec::new(), remap: Vec::new(), empty: true };
        }
        
        // 1. Build Vertex Map (Pos -> Triangles) and Canonical Remap
        let mut vertex_map: HashMap<Key, Vec<usize>> = HashMap::new();
        let mut first_occurrence: HashMap<Key, usize> = HashMap::new();
        let mut remap = vec![0; positions.len()];

        let get_pos = |i: usize| -> Vec3 {
            if i < positions.len() { positions[i] } else { vec3(0.0,0.0,0.0) }
        };

        let get_indices = |t: usize| -> (usize, usize, usize) {
            match &mesh.indices {
                Indices::None => (t*3, t*3+1, t*3+2),
                Indices::U8(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                Indices::U16(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                Indices::U32(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
            }
        };
        
        // Pass 1: Canonical IDs
        for i in 0..positions.len() {
            let key = Key::from(positions[i]);
            if !first_occurrence.contains_key(&key) {
                first_occurrence.insert(key, i);
            }
            remap[i] = *first_occurrence.get(&key).unwrap();
        }

        // Pass 2: Map Canonical Vertices to Triangles
        for t in 0..triangle_count {
            let (i0, i1, i2) = get_indices(t);
            let p0 = get_pos(i0);
            let p1 = get_pos(i1);
            let p2 = get_pos(i2);
            
            // We use the POSITION key to populate the map, which implicitly assumes canonical
            vertex_map.entry(Key::from(p0)).or_default().push(t);
            vertex_map.entry(Key::from(p1)).or_default().push(t);
            vertex_map.entry(Key::from(p2)).or_default().push(t);
        }

        // Pass 3: Scatter to vertex_to_triangles using Raw Indices
        // (So that looking up any raw index gives the neighbors of its position)
        let mut unified_topology = vec![Vec::new(); positions.len()];
        for (i, pos) in positions.iter().enumerate() {
            if let Some(tris) = vertex_map.get(&Key::from(*pos)) {
                unified_topology[i] = tris.clone();
            }
        }

        Self {
            vertex_to_triangles: unified_topology,
            remap,
            empty: false,
        }
    }

    /// performs a Breadth-First Search to find all connected triangles that are coplanar
    /// within the given tolerance (dot product of normals > tolerance).
    pub fn get_connected_coplanar(&self, mesh: &CpuMesh, start_tri: usize, tolerance: f32) -> Vec<usize> {
        if self.empty { return vec![start_tri]; }

        let positions = match &mesh.positions {
            Positions::F32(vec) => vec,
            _ => return vec![start_tri],
        };

        let get_indices = |t: usize| -> (usize, usize, usize) {
             match &mesh.indices {
                Indices::None => (t*3, t*3+1, t*3+2),
                Indices::U8(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                Indices::U16(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                Indices::U32(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
            }
        };

        let get_normal = |t: usize| -> Vec3 {
            let (i0, i1, i2) = get_indices(t);
            let p0 = positions[i0];
            let p1 = positions[i1];
            let p2 = positions[i2];
            (p1 - p0).cross(p2 - p0).normalize()
        };

        let start_normal = get_normal(start_tri);
        
        let mut selected = HashSet::new();
        let mut queue = VecDeque::new();

        selected.insert(start_tri);
        queue.push_back(start_tri);

        while let Some(current_tri) = queue.pop_front() {
            let (i0, i1, i2) = get_indices(current_tri);
            
            // Collect neighbors from all 3 vertices
            for &v_idx in &[i0, i1, i2] {
                if let Some(neighbors) = self.vertex_to_triangles.get(v_idx) {
                    for &neighbor_tri in neighbors {
                        if !selected.contains(&neighbor_tri) {
                            let neighbor_normal = get_normal(neighbor_tri);
                            if start_normal.dot(neighbor_normal) >= tolerance {
                                selected.insert(neighbor_tri);
                                queue.push_back(neighbor_tri);
                            }
                        }
                    }
                }
            }
        }

        selected.into_iter().collect()
    }

    /// Extracts the boundary loops from a set of triangles (representing a face).
    /// Returns a list of closed loops, where each loop is a list of positions.
    pub fn get_boundary_loops(&self, mesh: &CpuMesh, face_triangles: &[usize]) -> Vec<Vec<Vec3>> {
        use std::collections::HashMap;
        
        if face_triangles.is_empty() { return Vec::new(); }
        
        let positions = match &mesh.positions {
             Positions::F32(vec) => vec,
             _ => return Vec::new(),
        };

        // Helper key for vertex identification
        #[derive(PartialEq, Eq, Hash, Copy, Clone, Debug, PartialOrd, Ord)]
        struct Key { x: i64, y: i64, z: i64 }
        impl Key {
            fn from(v: Vec3) -> Self {
                const S: f32 = 10000.0;
                Self { x: (v.x * S) as i64, y: (v.y * S) as i64, z: (v.z * S) as i64 }
            }
        }

        // Helper to get indices from a triangle index
        let get_indices = |t: usize| -> (usize, usize, usize) {
            match &mesh.indices {
                Indices::None => (t*3, t*3+1, t*3+2),
                Indices::U8(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                Indices::U16(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                Indices::U32(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
            }
        };

        // 1. Count Edges to find Boundary
        // Key: Normalized Edge (min_key, max_key) -> Count
        // We also need to recover direction later, so we might need a better map or just reconstruct.
        // Actually, for chaining, we need a directed graph of valid edges.
        
        let mut edge_counts: HashMap<(Key, Key), usize> = HashMap::new();
        
        for &t in face_triangles {
            let (i0, i1, i2) = get_indices(t);
            let p0 = if i0 < positions.len() { positions[i0] } else { vec3(0.0,0.0,0.0) };
            let p1 = if i1 < positions.len() { positions[i1] } else { vec3(0.0,0.0,0.0) };
            let p2 = if i2 < positions.len() { positions[i2] } else { vec3(0.0,0.0,0.0) };
            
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
        
        let mut boundary_edges = Vec::new();
        for (edge, count) in edge_counts {
            if count == 1 {
                boundary_edges.push(edge);
            }
        }
        
        if boundary_edges.is_empty() { return Vec::new(); }
        
        // 2. Build Adjacency Graph for Boundary Edges
        // Since we normalized edges for counting, we lost direction (CCW vs CW).
        // However, for just getting the loop shape, direction might not matter if we just want continuity.
        // But for pocketing, CCW matters.
        // Re-direction logic:
        // We can just chain them ANY way, and then check signed area later? `generate_pocket` already fixes winding!
        // So undirected is fine.
        
        let mut graph: HashMap<Key, Vec<Key>> = HashMap::new();
        for (k_a, k_b) in boundary_edges {
            graph.entry(k_a).or_default().push(k_b);
            graph.entry(k_b).or_default().push(k_a);
        }
        
        // Map Keys back to Positions (using ANY vertex that matches)
        let mut key_to_pos: HashMap<Key, Vec3> = HashMap::new();
         for &t in face_triangles {
            let (i0, i1, i2) = get_indices(t);
            let p0 = if i0 < positions.len() { positions[i0] } else { continue };
            let p1 = if i1 < positions.len() { positions[i1] } else { continue };
            let p2 = if i2 < positions.len() { positions[i2] } else { continue };
            
            key_to_pos.entry(Key::from(p0)).or_insert(p0);
            key_to_pos.entry(Key::from(p1)).or_insert(p1);
            key_to_pos.entry(Key::from(p2)).or_insert(p2);
        }

        let mut result_loops = Vec::new();

        // Or just remove from graph.
        
        while !graph.is_empty() {
             // Pick start node
             // Prefer degree-1 (endpoints)
             // Sort to ensure determinism
             let mut candidates: Vec<Key> = graph.keys().cloned().collect();
             candidates.sort();
             
             // Prefer degree-1 (endpoints)
             let mut start_candidate = candidates[0];
             let mut found_endpoint = false;
             
             for k in &candidates {
                 if let Some(neighbors) = graph.get(k) {
                     if neighbors.len() == 1 {
                         start_candidate = *k;
                         found_endpoint = true;
                         break;
                     }
                 }
             }
             
             let mut curr = start_candidate;
             let mut path = Vec::new();
             
             if let Some(p) = key_to_pos.get(&curr) {
                 path.push(*p);
             }
             
             loop {
                 let next_opt = if let Some(neighbors) = graph.get_mut(&curr) {
                     if neighbors.is_empty() { None } else { Some(neighbors.pop().unwrap()) }
                 } else { None };
                 
                 // Clean up empty entries
                 if let Some(neighbors) = graph.get(&curr) {
                     if neighbors.is_empty() { graph.remove(&curr); }
                 }
                 
                 if let Some(next) = next_opt {
                     // Also remove reverse edge from 'next' to 'curr'
                     if let Some(n_neighbors) = graph.get_mut(&next) {
                         if let Some(pos) = n_neighbors.iter().position(|&x| x == curr) {
                             n_neighbors.remove(pos);
                         }
                         if n_neighbors.is_empty() { graph.remove(&next); }
                     }
                     
                     curr = next;
                     if let Some(p) = key_to_pos.get(&curr) {
                         path.push(*p);
                     }
                 } else {
                     break;
                 }
             }
             
             if path.len() >= 3 {
                 result_loops.push(path);
             }
        }
        
        result_loops
    }

}

#[cfg(test)]
mod tests {
    use super::*;
    use three_d::*;

    #[test]
    fn test_topology_basic() {
        let positions = vec![
            vec3(0.0, 0.0, 0.0),
            vec3(1.0, 0.0, 0.0),
            vec3(0.0, 1.0, 0.0),
        ];
        // 1 triangle, 3 vertices
        let indices = vec![0u32, 1, 2];
        
        let mesh = CpuMesh {
            positions: Positions::F32(positions),
            indices: Indices::U32(indices),
            ..Default::default()
        };
        
        let topo = MeshTopology::new(&mesh);
        assert!(!topo.empty);
        assert_eq!(topo.vertex_to_triangles.len(), 3);
        // Each vertex is part of triangle 0
        assert!(topo.vertex_to_triangles[0].contains(&0));
    }

    #[test]
    fn test_topology_soup() {
        // Two triangles sharing an edge, but defined as separate vertices (soup)
        // Tri 1: (0,0,0), (1,0,0), (0,1,0)
        // Tri 2: (1,0,0), (1,1,0), (0,1,0)
        // Shared vertices: (1,0,0) and (0,1,0)
        
        let positions = vec![
            // Tri 0
            vec3(0.0, 0.0, 0.0), // 0
            vec3(1.0, 0.0, 0.0), // 1 
            vec3(0.0, 1.0, 0.0), // 2
            // Tri 1
            vec3(1.0, 0.0, 0.0), // 3 (same as 1)
            vec3(1.1, 1.1, 0.0), // 4
            vec3(0.0, 1.0, 0.0), // 5 (same as 2)
        ];
        
        let mesh = CpuMesh {
            positions: Positions::F32(positions),
            indices: Indices::None,
            ..Default::default()
        };
        
        let topo = MeshTopology::new(&mesh);
        assert!(!topo.empty);
        
        // Vert 1 (Tri 0) and Vert 3 (Tri 1) are same pos.
        // topo.vertex_to_triangles[1] should contain 0 and 1.
        // topo.vertex_to_triangles[3] should ALSO contain 0 and 1 (because we unify).
        
        let tris_for_v1 = &topo.vertex_to_triangles[1];
        assert!(tris_for_v1.contains(&0));
        assert!(tris_for_v1.contains(&1));
        
        // Test connectivity
        let connected = topo.get_connected_coplanar(&mesh, 0, 0.9);
        assert!(connected.contains(&0));
        assert!(connected.contains(&1));
        assert_eq!(connected.len(), 2);
    }
}
