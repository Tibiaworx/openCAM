use std::path::Path;
use three_d::*;
use anyhow::Result;
use std::fs::File;

pub fn load_file(path: &Path) -> Result<CpuMesh> {
    let extension = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_lowercase();
    match extension.as_str() {
        "stl" => load_stl(path),
        "step" | "stp" => load_step(path),
        _ => Err(anyhow::anyhow!("Unsupported file extension")),
    }
}

fn load_stl(path: &Path) -> Result<CpuMesh> {
    let mut file = File::open(path)?;
    let stl = stl_io::read_stl(&mut file)?;
    
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    
    for face in stl.faces {
        let v1 = stl.vertices[face.vertices[0]];
        let v2 = stl.vertices[face.vertices[1]];
        let v3 = stl.vertices[face.vertices[2]];
        
        positions.push(vec3(v1[0], v1[1], v1[2]));
        positions.push(vec3(v2[0], v2[1], v2[2]));
        positions.push(vec3(v3[0], v3[1], v3[2]));
        
        let n = face.normal;
        let normal = vec3(n[0], n[1], n[2]);
        normals.push(normal);
        normals.push(normal);
        normals.push(normal);
    }
    
    Ok(CpuMesh {
        positions: Positions::F32(positions),
        normals: Some(normals),
        // No indices -> Triangle Soup
        ..Default::default()
    })
}

fn load_step(path: &Path) -> Result<CpuMesh> {
    use std::fs::read_to_string;
    use truck_stepio::r#in::Table;
    use truck_topology::Shell;
    use truck_meshalgo::tessellation::{MeshableShape, MeshedShape};
    use truck_polymesh::PolygonMesh;

    let raw_bytes = std::fs::read(path)?;
    let step_string = String::from_utf8(raw_bytes)
        .unwrap_or_else(|e| {
            let bytes = e.into_bytes();
            bytes.iter().map(|&b| if b.is_ascii() { b as char } else { ' ' }).collect()
        });
    let table = Table::from_step(&step_string)
        .ok_or_else(|| anyhow::anyhow!("Failed to parse STEP file"))?;

    let mut all_positions: Vec<Vec3> = Vec::new();
    let mut all_normals: Vec<Vec3> = Vec::new();

    let tolerance = 0.01;

    for (_id, shell_holder) in &table.shell {
        let compressed = match table.to_compressed_shell(shell_holder) {
            Ok(c) => c,
            Err(e) => {
                eprintln!("Warning: failed to convert shell {}: {:?}", _id, e);
                continue;
            }
        };

        let shell = match Shell::extract(compressed) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("Warning: failed to extract shell {}: {:?}", _id, e);
                continue;
            }
        };

        let meshed = shell.triangulation(tolerance);
        let polygon: PolygonMesh = meshed.to_polygon();

        let positions = polygon.positions();
        let normals = polygon.normals();
        let tri_faces = polygon.tri_faces();

        for face in tri_faces {
            let i0 = face[0].pos;
            let i1 = face[1].pos;
            let i2 = face[2].pos;

            let p0 = positions[i0];
            let p1 = positions[i1];
            let p2 = positions[i2];

            all_positions.push(vec3(p0.x as f32, p0.y as f32, p0.z as f32));
            all_positions.push(vec3(p1.x as f32, p1.y as f32, p1.z as f32));
            all_positions.push(vec3(p2.x as f32, p2.y as f32, p2.z as f32));

            let n = if let (Some(n0_idx), Some(n1_idx), Some(n2_idx)) =
                (face[0].nor, face[1].nor, face[2].nor)
            {
                if n0_idx < normals.len() && n1_idx < normals.len() && n2_idx < normals.len() {
                    let nn0 = normals[n0_idx];
                    let nn1 = normals[n1_idx];
                    let nn2 = normals[n2_idx];
                    all_normals.push(vec3(nn0.x as f32, nn0.y as f32, nn0.z as f32));
                    all_normals.push(vec3(nn1.x as f32, nn1.y as f32, nn1.z as f32));
                    all_normals.push(vec3(nn2.x as f32, nn2.y as f32, nn2.z as f32));
                    true
                } else {
                    false
                }
            } else {
                false
            };

            if !n {
                // Compute face normal from positions
                let v0 = vec3(p0.x as f32, p0.y as f32, p0.z as f32);
                let v1 = vec3(p1.x as f32, p1.y as f32, p1.z as f32);
                let v2 = vec3(p2.x as f32, p2.y as f32, p2.z as f32);
                let face_normal = (v1 - v0).cross(v2 - v0).normalize();
                all_normals.push(face_normal);
                all_normals.push(face_normal);
                all_normals.push(face_normal);
            }
        }
    }

    if all_positions.is_empty() {
        return Err(anyhow::anyhow!("No geometry found in STEP file"));
    }

    Ok(CpuMesh {
        positions: Positions::F32(all_positions),
        normals: Some(all_normals),
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn test_load_step_files() {
        let files = [
            r"C:\Users\BIG2\Desktop\DEV for BIG\pid-balancetriangle\pid-balancetriangle-main\download\11.国外某大佬使用lqr算法的自平衡三棱柱资料\Case\8002C_Wheel_Axle.STEP",
            r"C:\Users\BIG2\Desktop\DEV for BIG\pid-balancetriangle\pid-balancetriangle-main\download\11.国外某大佬使用lqr算法的自平衡三棱柱资料\Case\8002A_Shell_Motor.STEP",
        ];
        for file in &files {
            let path = PathBuf::from(file);
            if !path.exists() {
                eprintln!("Test STEP file not found: {}, skipping", file);
                continue;
            }
            let result = load_file(&path);
            match &result {
                Ok(mesh) => {
                    let count = match &mesh.positions {
                        Positions::F32(v) => v.len(),
                        _ => 0,
                    };
                    println!("{}: {} vertices ({} triangles)", path.file_name().unwrap().to_string_lossy(), count, count / 3);
                    assert!(count > 0, "Mesh should have vertices");
                    assert!(count % 3 == 0, "Vertex count should be multiple of 3");
                    if let Some(normals) = &mesh.normals {
                        assert_eq!(normals.len(), count, "Normals should match vertex count");
                    }
                }
                Err(e) => {
                    panic!("Failed to load {}: {}", file, e);
                }
            }
        }
    }
}
