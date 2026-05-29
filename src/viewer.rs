use eframe::{egui, Frame};
use three_d::*;
use std::sync::{Arc, Mutex};

use crate::loader;
use crate::camera_control::SolidWorksControl;
use crate::cam_geometry::Face;
use crate::topology::MeshTopology;
use crate::toolpath::{Tool, CuttingParameters, ToolpathStrategy, ContourSide, PocketMode, EntryStrategy, FacingMode, ToolpathMove};
use crate::tool_library::{ToolLibrary, LibraryTool, ToolType, draw_tool_profile};

#[derive(PartialEq, Clone, Copy, Debug)]
pub enum SelectionMode {
    Face,
    EdgeLoop,
}

#[derive(PartialEq, Clone, Copy, Debug)]
pub enum WcsMode {
    TopCenter,
    TopLeft, // Min X, Max Y
    TopRight, // Max X, Max Y
}

struct Scene {
    context: Context,
    camera: Camera,
    models: Vec<Gm<Mesh, PhysicalMaterial>>,
    cpu_models: Vec<CpuMesh>,
    topology: Vec<MeshTopology>, // topology cache
    ambient: AmbientLight,
    directional: DirectionalLight,
    control: SolidWorksControl,
    selected_model_index: Option<usize>,
    selected_triangle_indices: Vec<usize>, 
    highlight_model: Option<Gm<Mesh, PhysicalMaterial>>,
    highlight_edges: Option<Gm<Mesh, PhysicalMaterial>>, // For Edge Loops
    grid_model: Option<Gm<Mesh, PhysicalMaterial>>,
    
    // Stock System
    stock_model: Option<Gm<Mesh, PhysicalMaterial>>,
    stock_aabb: Option<AxisAlignedBoundingBox>,
    stock_padding: f32,
    
    // WCS
    wcs_mode: WcsMode,
    wcs_origin: Vec3,
    wcs_model: Option<Gm<Mesh, PhysicalMaterial>>,
    
    // Toolpath
    tool: Tool,
    cut_params: CuttingParameters,
    strategy: ToolpathStrategy,
    toolpath_model: Option<Gm<Mesh, PhysicalMaterial>>,
    last_toolpath_moves: Vec<ToolpathMove>, // Renamed from last_toolpath_points
    
    selected_face: Option<Face>, // Store the logical face
    selected_loop: Option<Vec<Vec3>>, // Specific loop (if in Loop Mode)
    selection_mode: SelectionMode,
    filter_tolerance: f32,
    smoothing_tolerance: f32, // New field
    
    debug_info: String,
    
    // CAM Depth Configuration
    cam_start_z: f32,
    cam_end_z: f32,
    contour_side: ContourSide,
    facing_mode: FacingMode,
    pocket_mode: PocketMode,
    entry_strategy: EntryStrategy,
    ramp_angle: f32,
    radial_stock: f32,
    axial_stock: f32,
    finishing_pass: bool,

    // Tool Library
    tool_library: ToolLibrary,
    selected_tool_index: Option<usize>,
    tool_edit_buffer: LibraryTool,
    show_tool_editor: bool,
    editing_existing_tool: Option<usize>,

    // Workflow
    loaded_filename: String,
}


impl Scene {
    fn strategy_name(&self) -> String {
        match self.strategy {
            ToolpathStrategy::Facing => "Facing",
            ToolpathStrategy::Contour => "Contour",
            ToolpathStrategy::Pocketing => "Pocket",
            ToolpathStrategy::Adaptive => "Adaptive",
        }.to_string()
    }

    fn new(context: Context) -> Self {
        let camera = Camera::new_perspective(
            Viewport::new_at_origo(1, 1),
            vec3(150.0, -150.0, 150.0), // Isometric Position (Front-Right-Top)
            vec3(0.0, 0.0, 0.0),        // Target
            vec3(0.0, 0.0, 1.0),        // Up Vector (Z-Up)
            degrees(45.0),
            1.0,  // Near Plane: 1.0mm
            50000.0, // Far Plane: Increased to 50k
        );

        let control = SolidWorksControl::new(vec3(9.0, 0.0, 0.0), 1.0, 100.0);
        // Lighting: Soft Ambient + Low Directional to avoid white blowout
        let ambient = AmbientLight::new(&context, 0.5, Srgba::WHITE);
        let directional = DirectionalLight::new(&context, 0.6, Srgba::WHITE, &vec3(-1.0, -1.0, -1.0));
        
        let grid_mesh = create_grid_cpu_mesh(200.0);
        // Keep Grid at Z=0.0
        let mut grid_mat = PhysicalMaterial::new_opaque(
            &context,
            &CpuMaterial {
                albedo: Srgba::new_opaque(50, 50, 50),
                roughness: 0.9,
                metallic: 0.0,
                ..Default::default()
            },
        );
        let grid_model = Some(Gm::new(Mesh::new(&context, &grid_mesh), grid_mat));

        let lib = ToolLibrary::load_or_default();
        let initial_tool = lib.tools.first().map(|lt| Tool::from(lt)).unwrap_or_default();

        Self {
            context,
            camera,
            models: Vec::new(),
            cpu_models: Vec::new(),
            topology: Vec::new(),
            ambient,
            directional,
            control,
            selected_model_index: None,
            selected_triangle_indices: Vec::new(),
            highlight_model: None,
            highlight_edges: None,
            grid_model,
            stock_model: None,
            stock_aabb: None,
            stock_padding: 5.0, // Default 5mm padding

            wcs_mode: WcsMode::TopCenter,
            wcs_origin: vec3(0.0, 0.0, 0.0),
            wcs_model: None,

            tool: initial_tool,
            cut_params: CuttingParameters::default(),
            strategy: ToolpathStrategy::Pocketing,
            toolpath_model: None,
            last_toolpath_moves: Vec::new(),

            selected_face: None,
            selected_loop: None,
            selection_mode: SelectionMode::Face,
            debug_info: String::new(),
            cam_start_z: 10.0,
            cam_end_z: 0.0,
            contour_side: ContourSide::Outside,
            facing_mode: FacingMode::RoughClearing,
            pocket_mode: PocketMode::ClearInside,
            entry_strategy: EntryStrategy::Helix,
            ramp_angle: 3.0,
            radial_stock: 0.0,
            axial_stock: 0.0,
            finishing_pass: false,

            filter_tolerance: 0.05,
            smoothing_tolerance: 0.0, // Default smoothing

            tool_library: lib,
            selected_tool_index: Some(0),
            tool_edit_buffer: LibraryTool::default(),
            show_tool_editor: false,
            editing_existing_tool: None,

            loaded_filename: "model".to_string(),
        }
    }

    fn render(&mut self, viewport: Viewport) {
        use eframe::glow::HasContext;
        
        self.camera.set_viewport(viewport);
        
        let x = viewport.x;
        let y = viewport.y;
        let width = viewport.width;
        let height = viewport.height;
        
        let render_target = RenderTarget::screen(&self.context, width, height);
        
        unsafe {
            self.context.enable(eframe::glow::SCISSOR_TEST);
            self.context.enable(eframe::glow::DEPTH_TEST);
            self.context.scissor(x, y, width as i32, height as i32);
            self.context.clear_color(0.9, 0.9, 0.95, 1.0); // Light Gray/Blueish Background
            // println!("Viewport: X={} Y={} W={} H={}", x, y, width, height); // DEBUG
            self.context.clear(eframe::glow::COLOR_BUFFER_BIT | eframe::glow::DEPTH_BUFFER_BIT);
        }
        
        // PASS 1: Opaques (Write Depth)
        let mut opaque_objects: Vec<&dyn Object> = Vec::new();
        for m in &self.models { opaque_objects.push(m as &dyn Object); }
        if let Some(ref grid) = self.grid_model { opaque_objects.push(grid as &dyn Object); }
        if let Some(ref highlight) = self.highlight_model { opaque_objects.push(highlight as &dyn Object); }
        if let Some(ref edges) = self.highlight_edges { opaque_objects.push(edges as &dyn Object); }
        
        render_target.render(&self.camera, &opaque_objects, &[&self.ambient, &self.directional]);

        // PASS 2: Transparents (Read Depth, No Write - handled by material)
        if let Some(ref stock) = self.stock_model {
             render_target.render(&self.camera, &[stock as &dyn Object], &[&self.ambient, &self.directional]);
        }
        if let Some(ref wcs) = self.wcs_model {
             render_target.render(&self.camera, &[wcs as &dyn Object], &[&self.ambient, &self.directional]);
        }
        if let Some(ref tp) = self.toolpath_model {
             render_target.render(&self.camera, &[tp as &dyn Object], &[&self.ambient, &self.directional]);
        }
        
        unsafe {
            self.context.disable(eframe::glow::SCISSOR_TEST);
        }
    }

    fn add_model(&mut self, mesh: CpuMesh) {
         let mut material = PhysicalMaterial::new_opaque(
            &self.context,
            &CpuMaterial {
                albedo: Srgba::new_opaque(200, 200, 200),
                roughness: 0.7,
                metallic: 0.5,
                ..Default::default()
            },
        );
        // Disable culling to ensure inverted models are visible (renders both sides)
        material.render_states.cull = Cull::None;
        
        let aabb = mesh.compute_aabb();
        let center = aabb.center();
        let size = aabb.size();
        let max_dim = size.x.max(size.y).max(size.z);
        
        let model = Gm::new(Mesh::new(&self.context, &mesh), material);
        
        // Compute topology BEFORE moving mesh into vector
        let topo = MeshTopology::new(&mesh);
        self.topology.push(topo);

        self.models.push(model);
        self.cpu_models.push(mesh);
        
        // Auto-center camera
        let target = vec3(center.x, center.y, center.z);
        let distance = max_dim * 2.0;
        let eye = target + vec3(0.0, 0.0, distance);
        
        let z_near = max_dim * 0.01;
        let z_far = max_dim * 50.0;
        
        self.camera = Camera::new_perspective(
            self.camera.viewport(),
            eye,
            target,
            vec3(0.0, 1.0, 0.0),
            degrees(45.0),
            z_near.max(0.1),
            z_far.max(1000.0),
        );
        
        self.control = SolidWorksControl::new(target, z_near, z_far);
        println!("Model added. bounds: {:?}, z_far: {}", aabb, z_far);
    }
    
    fn pick(&mut self, uv: (f32, f32)) {
        let x = uv.0 * 2.0 - 1.0;
        let y = 1.0 - uv.1 * 2.0;

        let clip_start = vec4(x, y, -1.0, 1.0);
        let clip_end   = vec4(x, y,  1.0, 1.0);

        let view_proj = self.camera.projection() * self.camera.view();
        let inv_view_proj = view_proj.invert().unwrap_or(Mat4::identity());

        let mut start = inv_view_proj * clip_start;
        start /= start.w;

        let mut end = inv_view_proj * clip_end;
        end /= end.w;

        let direction = (vec3(end.x, end.y, end.z) - vec3(start.x, start.y, start.z)).normalize();
        let ray_origin = self.camera.position();
        let ray_dir = direction;

        let mut closest_dist = f32::INFINITY;
        let mut hit_model_index = None;
        let mut hit_triangle_index = None;
        
        // let mut debug_str = format!("UV: ({:.2}, {:.2})\nRay Origin: {:.1?}\n", uv.0, uv.1, ray_origin);

        for (i, model) in self.models.iter().enumerate() {
            let aabb = model.aabb();
            // Simple bound check first
            if intersect_ray_aabb(*ray_origin, ray_dir, &aabb).is_some() {
                let mesh = &self.cpu_models[i];
                let positions = match &mesh.positions {
                    Positions::F32(vec) => vec,
                    _ => continue,
                };
                
                // Helper to get triangle vertices safely
                // Note: Now we might have Indices::U32 from loader
                 let get_tri_indices = |t: usize| -> (usize, usize, usize) {
                    match &mesh.indices {
                        Indices::None => (t*3, t*3+1, t*3+2),
                        Indices::U8(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                        Indices::U16(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                        Indices::U32(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                    }
                };

                let triangle_count = match &mesh.indices {
                     Indices::None => positions.len() / 3,
                     Indices::U8(v) => v.len() / 3,
                     Indices::U16(v) => v.len() / 3,
                     Indices::U32(v) => v.len() / 3,
                };

                for t in 0..triangle_count {
                    let (i0, i1, i2) = get_tri_indices(t);

                    if i0 >= positions.len() || i1 >= positions.len() || i2 >= positions.len() {
                        continue;
                    }

                    let p0 = positions[i0];
                    let p1 = positions[i1];
                    let p2 = positions[i2];

                    if let Some(dist) = intersect_ray_triangle(*ray_origin, ray_dir, p0, p1, p2) {
                        if dist < closest_dist {
                            closest_dist = dist;
                            hit_model_index = Some(i);
                            hit_triangle_index = Some(t);
                        }
                    }
                }
            }
        }
        
        self.selected_model_index = hit_model_index;
        // self.debug_info = debug_str;
        
        if let Some(tri_idx) = hit_triangle_index {
            println!("Picked Triangle: {}", tri_idx);
            
            if let Some(model_idx) = hit_model_index {
                // USE TOPOLOGY
                let mesh = &self.cpu_models[model_idx];
                let topo = &self.topology[model_idx];
                
                // Tolerance 0.98 is roughly 11 degrees deviation allowed, 
                // but usually strictly coplanar (1.0 or 0.999) is wanted for mechanical parts.
                let tolerance = 0.999; 
                let face_indices = topo.get_connected_coplanar(mesh, tri_idx, tolerance);
                
                println!("Selected {} triangles in face", face_indices.len());
                self.selected_triangle_indices = face_indices;
                
                // Construct Face Logic
                self.selected_face = Face::new(mesh, self.selected_triangle_indices.clone());
                
                if let Some(face) = &self.selected_face {
                    println!("Face created. Normal: {:.2?}, Loops: {}", face.normal, face.boundary_loops.len());
                    
                    // Logic for Edge Loop Selection
                    let mut loops_to_render = Vec::new();
                    
                    if self.selection_mode == SelectionMode::EdgeLoop {
                         // Find closest loop to hit point
                         let hit_point = *ray_origin + ray_dir * closest_dist;
                         
                         let mut best_loop_index = 0;
                         let mut min_dist_sq = f32::INFINITY;
                         
                         for (i, loop_poly) in face.boundary_loops.iter().enumerate() {
                             for v in &loop_poly.vertices {
                                 let d2 = v.distance2(hit_point);
                                 if d2 < min_dist_sq {
                                     min_dist_sq = d2;
                                     best_loop_index = i;
                                 }
                             }
                         }
                         
                         if !face.boundary_loops.is_empty() {
                             self.selected_loop = Some(face.boundary_loops[best_loop_index].vertices.clone());
                             loops_to_render.push(&face.boundary_loops[best_loop_index]);
                             println!("Selected Loop Index: {}", best_loop_index);
                             
                             // Smart Auto-Depth Logic
                             let model_aabb = self.models[model_idx].aabb();
                             let model_max_z = model_aabb.max().z;
                             let model_min_z = model_aabb.min().z;
                             
                             if let Some(first_pt) = face.boundary_loops[best_loop_index].vertices.first() {
                                 let loop_z = first_pt.z;
                                 
                                 // If loop is at the top, assume we want to cut down to bottom (e.g. external profile)
                                 // Otherwise, cut from top down to this loop (e.g. pocket floor)
                                 
                                 self.cam_start_z = model_max_z;
                                 
                                 if (loop_z - model_max_z).abs() < 0.1 {
                                     self.cam_end_z = model_min_z; // Top selected -> Cut to bottom
                                 } else {
                                     self.cam_end_z = loop_z; // Specific depth selected
                                 }
                             }
                         }
                    } else {
                        // Face Mode: Select all
                        self.selected_loop = None;
                        for l in &face.boundary_loops { loops_to_render.push(l); }
                        
                        let model_aabb = self.models[model_idx].aabb();
                        let model_max_z = model_aabb.max().z;
                        let model_min_z = model_aabb.min().z;
                        let face_z = face.center.z;
                        
                        self.cam_start_z = model_max_z;
                        
                        if (face_z - model_max_z).abs() < 0.1 {
                             self.cam_end_z = model_min_z;
                        } else {
                             self.cam_end_z = face_z;
                        }
                    }

                    // Create Edge Mesh (Prisms)
                    let mut edge_positions = Vec::new();
                    let mut edge_normals = Vec::new();
                    
                    // Thickness
                    let model_size = self.models[model_idx].aabb().size().magnitude();
                    let thickness = model_size * 0.003; // Slightly thicker
                    
                    for loop_poly in loops_to_render {
                        for i in 0..loop_poly.vertices.len() {
                            // Link i to i+1
                            if !loop_poly.closed && i == loop_poly.vertices.len() - 1 { break; }
                            
                            let p0 = loop_poly.vertices[i];
                            let p1 = loop_poly.vertices[(i + 1) % loop_poly.vertices.len()];
                            
                            let dir = (p1 - p0).normalize();
                            let up = vec3(0.0, 0.0, 1.0);
                            let mut right = dir.cross(up);
                            if right.magnitude2() < 0.001 {
                                right = dir.cross(vec3(0.0, 1.0, 0.0));
                            }
                            right = right.normalize();
                            let up = right.cross(dir).normalize();
                            
                            let w = right * thickness;
                            let h = up * thickness;
                            
                            let v0 = p0 - w - h;
                            let v1 = p0 + w - h;
                            let v2 = p0 + w + h;
                            let v3 = p0 - w + h;
                            
                            let v4 = p1 - w - h;
                            let v5 = p1 + w - h;
                            let v6 = p1 + w + h;
                            let v7 = p1 - w + h;
                            
                            let mut push_quad = |a, b, c, d, n: Vec3| {
                                edge_positions.push(a); edge_normals.push(n);
                                edge_positions.push(b); edge_normals.push(n);
                                edge_positions.push(c); edge_normals.push(n);
                                
                                edge_positions.push(a); edge_normals.push(n);
                                edge_positions.push(c); edge_normals.push(n);
                                edge_positions.push(d); edge_normals.push(n);
                            };
                            
                            push_quad(v0, v1, v5, v4, -up);
                            push_quad(v1, v2, v6, v5, right);
                            push_quad(v2, v3, v7, v6, up);
                            push_quad(v3, v0, v4, v7, -right);
                        }
                    }
                    
                    let edge_mesh = CpuMesh {
                        positions: Positions::F32(edge_positions),
                        normals: Some(edge_normals),
                        indices: Indices::None,
                        ..Default::default()
                    };
                    
                    let color = if self.selection_mode == SelectionMode::EdgeLoop {
                         Srgba::new_opaque(255, 255, 0) // Yellow for Loop
                    } else {
                         Srgba::new_opaque(0, 255, 0) // Green for Face
                    };
                    
                    let mut mat = PhysicalMaterial::new_opaque(
                        &self.context,
                        &CpuMaterial {
                            albedo: color,
                            roughness: 0.8,
                            metallic: 0.1,
                            emissive: color,
                            ..Default::default()
                        }
                    );
                    mat.render_states.cull = Cull::None;
                    
                    self.highlight_edges = Some(Gm::new(Mesh::new(&self.context, &edge_mesh), mat));
                    
                }

            } else {
                 self.selected_triangle_indices = vec![tri_idx];
                 self.selected_face = None;
                 self.highlight_edges = None;
                 self.selected_loop = None;
            }

            // Create highlight mesh
            if let Some(model_idx) = hit_model_index {
                let model_size = self.models[model_idx].aabb().size().magnitude();
                let offset_mag = model_size * 0.0005; // Slightly offset to avoid z-fighting

                let mesh = &self.cpu_models[model_idx];
                let positions = match &mesh.positions {
                    Positions::F32(vec) => vec,
                    _ => &Vec::new(),
                };
                
                 let get_tri_indices = |t: usize| -> (usize, usize, usize) {
                    match &mesh.indices {
                        Indices::None => (t*3, t*3+1, t*3+2),
                        Indices::U8(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                        Indices::U16(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                        Indices::U32(v) => (v[t*3] as usize, v[t*3+1] as usize, v[t*3+2] as usize),
                    }
                };

                let mut highlight_positions = Vec::new();
                let mut highlight_normals = Vec::new();
                
                for &sel_tri in &self.selected_triangle_indices {
                    let (i0, i1, i2) = get_tri_indices(sel_tri);
                    
                    if i0 >= positions.len() || i1 >= positions.len() || i2 >= positions.len() { continue; }

                    let p0 = positions[i0];
                    let p1 = positions[i1];
                    let p2 = positions[i2];
                    
                    let n_unorm = (p1 - p0).cross(p2 - p0);
                    let n = if n_unorm.magnitude2() > 0.0000001 {
                        n_unorm.normalize()
                    } else {
                        vec3(0.0, 1.0, 0.0)
                    };
                    
                    // Push out along normal
                    let offset = n * offset_mag;
                    
                    highlight_positions.push(p0 + offset);
                    highlight_positions.push(p1 + offset);
                    highlight_positions.push(p2 + offset);
                    
                    highlight_normals.push(n);
                    highlight_normals.push(n);
                    highlight_normals.push(n);
                }
                
                let highlight_mesh = CpuMesh {
                    positions: Positions::F32(highlight_positions),
                    normals: Some(highlight_normals),
                    indices: Indices::None, // Render as soup
                    ..Default::default()
                };
                
                let mut material = PhysicalMaterial::new_opaque(
                    &self.context,
                    &CpuMaterial {
                        albedo: Srgba::new_opaque(255, 50, 50), // Red
                        roughness: 1.0,
                        metallic: 0.0,
                        emissive: Srgba::new_opaque(100, 0, 0),
                        ..Default::default()
                    },
                );
                material.render_states.cull = Cull::None;
                
                self.highlight_model = Some(Gm::new(Mesh::new(&self.context, &highlight_mesh), material));
            }
            
        } else {
            self.selected_triangle_indices.clear();
            self.highlight_model = None;
            self.highlight_edges = None;
        }

        // Highlight coloring
        for (i, model) in self.models.iter_mut().enumerate() {
             if Some(i) == self.selected_model_index {
                 model.material.albedo = Srgba::new_opaque(255, 200, 100); // Light Orange for selected model
             } else {
                 model.material.albedo = Srgba::new_opaque(200, 200, 200); // Gray
             }
        }
    }

    fn align_selection_to_bed(&mut self) {
        if let (Some(face), Some(model_idx)) = (&self.selected_face, self.selected_model_index) {
            let normal = face.normal;
            let center = face.center;
            
            // Target: Down (-Z)
            let target = vec3(0.0, 0.0, -1.0);
            
            // Rotation
            let rotation = Quaternion::from_arc(normal, target, None);
            let rot_mat = Mat4::from(rotation);
            
            // Where will the center be after rotation?
            let rotated_center = rot_mat.transform_point(Point3::from_vec(center));
            let rotated_center_vec = vec3(rotated_center.x, rotated_center.y, rotated_center.z);
            
            // Translation: Move rotated center to origin (0,0,0)
            let translation = -rotated_center_vec;
            let trans_mat = Mat4::from_translation(translation);
            
            let transform = trans_mat * rot_mat;
            let normal_transform = rotation; // Normals only need rotation
            
            // Apply to CPU Mesh
            let mesh = &mut self.cpu_models[model_idx];
            
            // Update Positions
            if let Positions::F32(ref mut positions) = mesh.positions {
                for p in positions {
                    let new_p = transform.transform_point(Point3::from_vec(*p));
                    *p = vec3(new_p.x, new_p.y, new_p.z);
                }
            }
            
            // Update Normals
            if let Some(ref mut normals) = mesh.normals {
                for n in normals {
                    *n = normal_transform.rotate_vector(*n);
                }
            }
            
            // Re-upload to GPU
            // We need to assume new material or same. COPY old material?
            // Scene stores Gm<Mesh, PhysicalMaterial>.
            // We'll reconstruct it.
            let old_model = &self.models[model_idx];
            // Re-create Material
             let mut new_material = PhysicalMaterial::new_opaque(
                &self.context,
                &CpuMaterial {
                    albedo: Srgba::new_opaque(200, 200, 200),
                    roughness: 0.7,
                    metallic: 0.5,
                    ..Default::default()
                },
            );
            new_material.render_states.cull = Cull::None;
            
            self.models[model_idx] = Gm::new(Mesh::new(&self.context, mesh), new_material);
            
            // Re-compute Topology
            let new_topo = MeshTopology::new(mesh);
            self.topology[model_idx] = new_topo;
            
            // Clear Selection
            self.selected_face = None;
            self.selected_triangle_indices.clear();
            self.highlight_model = None;
            self.highlight_edges = None;
            self.selected_model_index = None;
            
            println!("Aligned model to bed.");
            
            // Re-center Orbit on the Geometry Center (not just the Origin)
            let aabb = self.models[model_idx].aabb();
            let new_center = aabb.center();
            let center_vec = vec3(new_center.x, new_center.y, new_center.z);
            
            self.control.target = center_vec;
            
            // Optional: Adjust camera to look at new center?
            // self.camera...
             // Keep camera direction but shift position?
            let current_dir = self.camera.view_direction();
            let current_dist = (self.camera.position() - self.control.target).magnitude(); // usage of old target?
             // Actually self.control.target was just updated. 
            
             // Simply let the control handle it? Or we need to move camera?
             // If we only move target, camera stays. Orbit will jump to new radius.
             // Let's reposition camera to look at new center from same relative angle.
            let offset = -current_dir * 300.0; // arbitrary distance or keep current?
            // Let's just use a default nice view.
             let max_dim = aabb.size().magnitude();
             let dist = max_dim * 1.5;
             let new_eye = center_vec - current_dir * dist;
             
             // Check if dist is too small
             if dist > 0.1 {
                 self.camera = Camera::new_perspective(
                    self.camera.viewport(),
                    new_eye,
                    center_vec,
                    vec3(0.0, 0.0, 1.0), // Z-Up
                    degrees(45.0),
                    1.0, // Near
                    50000.0, // Far
                );
                // Also update control limits?
                self.control.min_distance = max_dim * 0.01;
                self.control.max_distance = max_dim * 50.0;
             }
        }
    }
    fn update_wcs(&mut self) {
        if let Some(aabb) = self.stock_aabb {
            let min = aabb.min();
            let max = aabb.max();
            let center = aabb.center();
            
            let origin = match self.wcs_mode {
                WcsMode::TopCenter => vec3(center.x, center.y, max.z),
                WcsMode::TopLeft => vec3(min.x, max.y, max.z),
                WcsMode::TopRight => vec3(max.x, max.y, max.z),
            };
            self.wcs_origin = origin;
            
            // Create Visual (Magenta Sphere)
            let mut mesh = CpuMesh::sphere(16);
            // Scale to 1mm (half of previous 2mm cube scale) and Translate
            let transform = Mat4::from_translation(origin) * Mat4::from_scale(1.0);
            mesh.transform(&transform).unwrap();
            
            let mut mat = PhysicalMaterial::new_opaque(
                &self.context,
                &CpuMaterial {
                    albedo: Srgba::new_opaque(255, 0, 255), // Magenta
                    roughness: 1.0,
                    metallic: 0.0,
                    emissive: Srgba::new_opaque(200, 0, 200),
                    ..Default::default()
                }
            );
            mat.render_states.cull = Cull::None;
            self.wcs_model = Some(Gm::new(Mesh::new(&self.context, &mesh), mat));
        } else {
            self.wcs_model = None;
        }
    }
}

fn intersect_ray_aabb(origin: Vec3, dir: Vec3, aabb: &AxisAlignedBoundingBox) -> Option<f32> {
    let min = aabb.min();
    let max = aabb.max();
    
    let mut tmin = (min.x - origin.x) / dir.x;
    let mut tmax = (max.x - origin.x) / dir.x;
    
    if tmin > tmax { std::mem::swap(&mut tmin, &mut tmax); }
    
    let mut tymin = (min.y - origin.y) / dir.y;
    let mut tymax = (max.y - origin.y) / dir.y;
    
    if tymin > tymax { std::mem::swap(&mut tymin, &mut tymax); }
    
    if (tmin > tymax) || (tymin > tmax) { return None; }
    
    if tymin > tmin { tmin = tymin; }
    if tymax < tmax { tmax = tymax; }
    
    let mut tzmin = (min.z - origin.z) / dir.z;
    let mut tzmax = (max.z - origin.z) / dir.z;
    
    if tzmin > tzmax { std::mem::swap(&mut tzmin, &mut tzmax); }
    
    if (tmin > tzmax) || (tzmin > tmax) { return None; }
    
    if tzmin > tmin { tmin = tzmin; }
    
    if tmin < 0.0 { 
        if tmax > 0.0 { return Some(0.0); } 
        return None; 
    }
    
    Some(tmin)
}

fn create_grid_cpu_mesh(size: f32) -> CpuMesh {
    // size = total size
    let step = 10.0;
    let half = size / 2.0;
    let thickness = 0.5; // Visual line thickness
    
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    
    // Helper to make a box
    let mut push_box = |p0: Vec3, p1: Vec3, w: f32, h: f32| {
        let dir = (p1 - p0).normalize();
        let up = vec3(0.0, 0.0, 1.0); // Z is up
        let mut right = dir.cross(up);
        if right.magnitude2() < 0.001 {
             right = vec3(1.0, 0.0, 0.0);
        }
        right = right.normalize();
        
        let w_vec = right * w * 0.5;
        let h_vec = vec3(0.0, 0.0, 1.0) * h * 0.5; 
        

        let v2 = p0 + w_vec + h_vec;
        let v3 = p0 - w_vec + h_vec;


        let v6 = p1 + w_vec + h_vec;
        let v7 = p1 - w_vec + h_vec;

        let normal_up = vec3(0.0, 0.0, 1.0);
        // Top Face
        positions.push(v3); positions.push(v2); positions.push(v6);
        positions.push(v3); positions.push(v6); positions.push(v7);
        for _ in 0..6 { normals.push(normal_up); }
    };

    let mut y: f32 = -half;
    while y <= half + 0.001 {
        let p0 = vec3(-half, y, 0.0);
        let p1 = vec3(half, y, 0.0);
        let t = if y.abs() < 0.001 { thickness * 2.0 } else { thickness };
        push_box(p0, p1, t, 0.1);    
        y += step;
    }
    
    let mut x: f32 = -half;
    while x <= half + 0.001 {
        let p0 = vec3(x, -half, 0.0);
        let p1 = vec3(x, half, 0.0);
        let t = if x.abs() < 0.001 { thickness * 2.0 } else { thickness };
        push_box(p0, p1, t, 0.1);
        x += step;
    }

    CpuMesh {
        positions: Positions::F32(positions),
        normals: Some(normals),
        indices: Indices::None,
        ..Default::default()
    }
}


    


fn intersect_ray_triangle(origin: Vec3, dir: Vec3, v0: Vec3, v1: Vec3, v2: Vec3) -> Option<f32> {
    const EPSILON: f32 = 0.0000001;
    let edge1 = v1 - v0;
    let edge2 = v2 - v0;
    let h = dir.cross(edge2);
    let a = edge1.dot(h);
    
    if a > -EPSILON && a < EPSILON {
        return None; 
    }
    
    let f = 1.0 / a;
    let s = origin - v0;
    let u = f * s.dot(h);
    
    if u < 0.0 || u > 1.0 {
        return None;
    }
    
    let q = s.cross(edge1);
    let v = f * dir.dot(q);
    
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    
    let t = f * edge2.dot(q);
    
    if t > EPSILON {
        return Some(t);
    }

    None
}

struct ThreadSafeScene(Scene);
unsafe impl Send for ThreadSafeScene {}
unsafe impl Sync for ThreadSafeScene {}

pub struct Viewer {
    scene: Arc<Mutex<ThreadSafeScene>>,
}

impl Viewer {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let gl = cc.gl.as_ref().expect("No GL context provided").clone();
        let context = Context::from_gl_context(gl).unwrap();
        let scene = Scene::new(context);
        Self {
            scene: Arc::new(Mutex::new(ThreadSafeScene(scene))),
        }
    }
}

// NOTE: VertexKey logic has been moved to loader usage (or implicitly handled by topology)
// The inline VertexKey structure in previous viewer.rs is no longer needed for internal logic
// as we delegate connectivity to topology.rs.

fn create_stock_mesh(aabb: &AxisAlignedBoundingBox) -> CpuMesh {
    let min = aabb.min();
    let max = aabb.max();
    let t = 0.5; // Thickness of the wireframe beams (0.5mm radius approx)

    let mut positions = Vec::new();
    let mut normals = Vec::new();
    // Indices::None -> Triangle Soup
    
    // Helper to add a beam (long thin box)
    let mut add_box = |b_min: Vec3, b_max: Vec3| {
        // 8 Corners of the beam
        let p0 = vec3(b_min.x, b_min.y, b_min.z);
        let p1 = vec3(b_max.x, b_min.y, b_min.z);
        let p2 = vec3(b_max.x, b_max.y, b_min.z);
        let p3 = vec3(b_min.x, b_max.y, b_min.z);
        let p4 = vec3(b_min.x, b_min.y, b_max.z);
        let p5 = vec3(b_max.x, b_min.y, b_max.z);
        let p6 = vec3(b_max.x, b_max.y, b_max.z);
        let p7 = vec3(b_min.x, b_max.y, b_max.z);
        
        let mut add_quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3, n: Vec3| {
            // Triangle 1
            positions.push(a); normals.push(n);
            positions.push(b); normals.push(n);
            positions.push(d); normals.push(n);
            
            // Triangle 2
            positions.push(b); normals.push(n);
            positions.push(c); normals.push(n);
            positions.push(d); normals.push(n);
        };
        
        add_quad(p0, p1, p5, p4, vec3(0.0, -1.0, 0.0)); // Front (y-min)
        add_quad(p1, p2, p6, p5, vec3(1.0, 0.0, 0.0)); // Right (x-max)
        add_quad(p2, p3, p7, p6, vec3(0.0, 1.0, 0.0)); // Back (y-max)
        add_quad(p3, p0, p4, p7, vec3(-1.0, 0.0, 0.0)); // Left (x-min)
        add_quad(p4, p5, p6, p7, vec3(0.0, 0.0, 1.0)); // Top (z-max)
        add_quad(p3, p2, p1, p0, vec3(0.0, 0.0, -1.0)); // Bottom (z-min)
    };
    
    // X-Beams
    add_box(vec3(min.x, min.y-t, min.z-t), vec3(max.x, min.y+t, min.z+t));
    add_box(vec3(min.x, max.y-t, min.z-t), vec3(max.x, max.y+t, min.z+t));
    add_box(vec3(min.x, min.y-t, max.z-t), vec3(max.x, min.y+t, max.z+t));
    add_box(vec3(min.x, max.y-t, max.z-t), vec3(max.x, max.y+t, max.z+t));
    
    // Y-Beams
    add_box(vec3(min.x-t, min.y, min.z-t), vec3(min.x+t, max.y, min.z+t));
    add_box(vec3(max.x-t, min.y, min.z-t), vec3(max.x+t, max.y, min.z+t));
    add_box(vec3(min.x-t, min.y, max.z-t), vec3(min.x+t, max.y, max.z+t));
    add_box(vec3(max.x-t, min.y, max.z-t), vec3(max.x+t, max.y, max.z+t));
    
    // Z-Beams
    add_box(vec3(min.x-t, min.y-t, min.z), vec3(min.x+t, min.y+t, max.z));
    add_box(vec3(max.x-t, min.y-t, min.z), vec3(max.x+t, min.y+t, max.z));
    add_box(vec3(max.x-t, max.y-t, min.z), vec3(max.x+t, max.y+t, max.z));
    add_box(vec3(min.x-t, max.y-t, min.z), vec3(min.x+t, max.y+t, max.z));

    CpuMesh {
        positions: Positions::F32(positions),
        normals: Some(normals),
        indices: Indices::None,
        ..Default::default()
    }
}

fn create_path_mesh(points: &[Vec3]) -> CpuMesh {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    // Wire thickness
    let t = 0.005; 
    
    let mut add_quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3, n: Vec3| {
        positions.push(a); normals.push(n);
        positions.push(b); normals.push(n);
        positions.push(d); normals.push(n);
        positions.push(b); normals.push(n);
        positions.push(c); normals.push(n);
        positions.push(d); normals.push(n);
    };

    let mut add_box = |b_min: Vec3, b_max: Vec3| {
        let p0 = vec3(b_min.x, b_min.y, b_min.z);
        let p1 = vec3(b_max.x, b_min.y, b_min.z);
        let p2 = vec3(b_max.x, b_max.y, b_min.z);
        let p3 = vec3(b_min.x, b_max.y, b_min.z);
        let p4 = vec3(b_min.x, b_min.y, b_max.z);
        let p5 = vec3(b_max.x, b_min.y, b_max.z);
        let p6 = vec3(b_max.x, b_max.y, b_max.z);
        let p7 = vec3(b_min.x, b_max.y, b_max.z);
        
        add_quad(p0, p1, p5, p4, vec3(0.0, -1.0, 0.0));
        add_quad(p1, p2, p6, p5, vec3(1.0, 0.0, 0.0));
        add_quad(p2, p3, p7, p6, vec3(0.0, 1.0, 0.0));
        add_quad(p3, p0, p4, p7, vec3(-1.0, 0.0, 0.0));
        add_quad(p4, p5, p6, p7, vec3(0.0, 0.0, 1.0));
        add_quad(p3, p2, p1, p0, vec3(0.0, 0.0, -1.0));
    };

    if points.len() > 1 {
        for i in 0..points.len()-1 {
            let p0 = points[i];
            let p1 = points[i+1];
            // Simple Axis Aligned Box for visualization (works well for facing)
            let min = vec3(p0.x.min(p1.x)-t, p0.y.min(p1.y)-t, p0.z.min(p1.z)-t);
            let max = vec3(p0.x.max(p1.x)+t, p0.y.max(p1.y)+t, p0.z.max(p1.z)+t);
            add_box(min, max);
        }
    }

    CpuMesh {
        positions: Positions::F32(positions),
        normals: Some(normals),
        indices: Indices::None,
        ..Default::default()
    }
}

fn create_stock_material(context: &Context) -> PhysicalMaterial {
    let mut mat = PhysicalMaterial::new_opaque(
        context,
        &CpuMaterial {
            albedo: Srgba::new_opaque(0, 100, 255), // Solid Blue Lines
            roughness: 1.0,
            metallic: 0.0,
            ..Default::default()
        }
    );
    mat.render_states.cull = Cull::None; // Draw all lines
    mat
}

fn create_colored_path_mesh(moves: &[ToolpathMove]) -> CpuMesh {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut colors = Vec::new();

    let radius = 0.15;

    for mov in moves {
        let start = mov.from;
        let end = mov.to;
        let diff = end - start;
        let len = diff.magnitude();
        if len < 0.001 { continue; }
        let dir = diff / len;

        let color = if mov.is_rapid {
            Srgba::new(255, 0, 0, 255)
        } else {
            Srgba::new(255, 255, 0, 255)
        };

        let up = if dir.z.abs() > 0.9 { vec3(1.0, 0.0, 0.0) } else { vec3(0.0, 0.0, 1.0) };
        let right = dir.cross(up).normalize();
        let up_perp = right.cross(dir).normalize();

        let mut edge_verts = Vec::with_capacity(6);
        for i in 0..3 {
            let angle = (i as f32) * std::f32::consts::PI * 2.0 / 3.0;
            let offset = right * angle.cos() + up_perp * angle.sin();
            edge_verts.push(start + offset * radius);
            edge_verts.push(end + offset * radius);
        }

        let sides = [(0usize, 1, 2, 3), (2, 3, 4, 5), (4, 5, 0, 1)];
        for (s1, e1, s2, e2) in sides {
            let vs1 = edge_verts[s1];
            let ve1 = edge_verts[e1];
            let vs2 = edge_verts[s2];
            let ve2 = edge_verts[e2];

            let n = (ve1 - vs1).cross(ve2 - vs1).normalize();

            positions.push(vs1); normals.push(n); colors.push(color);
            positions.push(ve1); normals.push(n); colors.push(color);
            positions.push(ve2); normals.push(n); colors.push(color);

            positions.push(vs1); normals.push(n); colors.push(color);
            positions.push(ve2); normals.push(n); colors.push(color);
            positions.push(vs2); normals.push(n); colors.push(color);
        }
    }

    CpuMesh {
        positions: Positions::F32(positions),
        normals: Some(normals),
        colors: Some(colors),
        ..Default::default()
    }
}
impl eframe::App for Viewer {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut Frame) {
        egui::SidePanel::left("side_panel").min_width(250.0).show(ctx, |ui| {
             // println!("SidePanel Width: {}", ui.available_width());
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.heading("Controls");
            
             // Debug Label
             ui.label("DEBUG: Stock System V3");

             ui.separator();
             ui.heading("Stock Definition");
             if let Ok(mut scene) = self.scene.lock() {
                 let mut should_autosize = false;
                 if ui.add(egui::DragValue::new(&mut scene.0.stock_padding).speed(0.1).prefix("XY Padding: ").suffix(" mm")).changed() {
                     should_autosize = true;
                 }
                 
                 if ui.button("Auto-Size Stock").clicked() {
                      should_autosize = true;
                 }

                 if should_autosize {
                      let mut combined_aabb: Option<AxisAlignedBoundingBox> = None;
                      for m in &scene.0.models {
                          let aabb = m.aabb();
                          if combined_aabb.is_none() {
                              combined_aabb = Some(aabb);
                          } else {
                              combined_aabb.as_mut().unwrap().expand_with_aabb(&aabb);
                          }
                      }
                      
                      if let Some(aabb) = combined_aabb {
                          let min = aabb.min();
                          let max = aabb.max();
                          let p = scene.0.stock_padding;
                          
                          let stock_min = vec3(min.x - p, min.y - p, 0.01);
                          let stock_max = vec3(max.x + p, max.y + p, max.z);
                          
                          let stock_aabb = AxisAlignedBoundingBox::new_with_positions(&[stock_min, stock_max]);
                          scene.0.stock_aabb = Some(stock_aabb);
                          
                          let mesh = create_stock_mesh(&stock_aabb);
                          let mat = create_stock_material(&scene.0.context);
                          scene.0.stock_model = Some(Gm::new(Mesh::new(&scene.0.context, &mesh), mat));
                          scene.0.update_wcs();
                      }
                 }
                 
                 // Height logic
                let mut changed = false;
                let mut new_height = 0.0;
                
                if let Some(aabb) = scene.0.stock_aabb {
                    let mut height = aabb.max().z;
                    if ui.add(egui::DragValue::new(&mut height).speed(1.0).prefix("Height: ")).changed() {
                        new_height = height;
                        changed = true;
                    }
                }
                
                if changed {
                    if let Some(aabb) = scene.0.stock_aabb {
                         let min = aabb.min();
                         let max = aabb.max();
                         let new_max = vec3(max.x, max.y, new_height);
                         let new_aabb = AxisAlignedBoundingBox::new_with_positions(&[min, new_max]);
                         scene.0.stock_aabb = Some(new_aabb);
                         
                         let mesh = create_stock_mesh(&new_aabb);
                         let mat = create_stock_material(&scene.0.context); // Assuming Cull::None for single model
                         scene.0.stock_model = Some(Gm::new(Mesh::new(&scene.0.context, &mesh), mat));
                         scene.0.update_wcs();
                     }
                }
             }
             ui.separator();

            ui.label("Rotate: MMB or RMB Drag");
            ui.label("Rotate: MMB or RMB Drag");
            ui.label("Pan: Ctrl + MMB");
            ui.label("Zoom: Scroll");
            
            ui.separator();
            ui.heading("Work Coordinates (WCS)");
             if let Ok(mut scene) = self.scene.lock() {
                  let mut changed = false;
                  egui::ComboBox::from_label("Preset")
                      .selected_text(format!("{:?}", scene.0.wcs_mode))
                      .show_ui(ui, |ui| {
                          if ui.selectable_value(&mut scene.0.wcs_mode, WcsMode::TopCenter, "Top Center").clicked() { changed = true; }
                          if ui.selectable_value(&mut scene.0.wcs_mode, WcsMode::TopLeft, "Top Left (Min X, Max Y)").clicked() { changed = true; }
                          if ui.selectable_value(&mut scene.0.wcs_mode, WcsMode::TopRight, "Top Right (Max X, Max Y)").clicked() { changed = true; }
                      });
                  
                  ui.label(format!("Origin: {:.2}, {:.2}, {:.2}", scene.0.wcs_origin.x, scene.0.wcs_origin.y, scene.0.wcs_origin.z));
                  
                  if changed {
                      scene.0.update_wcs();
                  }
             }

            
            if ui.button("Open File").clicked() {
                if let Some(path) = rfd::FileDialog::new()
                    .add_filter("CAD", &["stl", "step", "stp"])
                    .pick_file() {
                   
                   let scene_ref = self.scene.clone();
                   if let Ok(mut scene) = scene_ref.lock() {
                       if let Some(stem) = path.file_stem() {
                            scene.0.loaded_filename = stem.to_string_lossy().to_string();
                       }
                   }

                   match loader::load_file(&path) {
                       Ok(mesh) => {
                           if let Ok(mut scene) = scene_ref.lock() {
                               let scene_inner = &mut scene.0;
                               scene_inner.add_model(mesh);
                               
                               // Reset selection
                               scene_inner.selected_model_index = Some(scene_inner.models.len() - 1);
                               scene_inner.selected_triangle_indices.clear();
                               scene_inner.highlight_model = None;
                               scene_inner.highlight_edges = None;
                               scene_inner.selected_face = None;
                               scene_inner.selected_loop = None;
                               scene_inner.toolpath_model = None;
                               
                               // Dynamic Grid Sizing
                               if let Some(model) = scene_inner.models.last() {
                                    let aabb = model.aabb();
                                    let size = aabb.size().magnitude();
                                    let grid_size = (size * 1.5).max(200.0);
                                    
                                    let grid_mesh = create_grid_cpu_mesh(grid_size);
                                     let mut grid_mat = PhysicalMaterial::new_opaque(
                                        &scene_inner.context,
                                        &CpuMaterial {
                                            albedo: Srgba::new_opaque(50, 50, 50),
                                            roughness: 0.9,
                                            metallic: 0.0,
                                            ..Default::default()
                                        },
                                    );
                                    scene_inner.grid_model = Some(Gm::new(Mesh::new(&scene_inner.context, &grid_mesh), grid_mat));
                               }
                           }
                       }
                       Err(e) => eprintln!("Error loading file: {}", e),
                   }
                }
            }

            if ui.button("Unload Model").clicked() {
                if let Ok(mut scene) = self.scene.lock() {
                    let scene_inner = &mut scene.0;
                    scene_inner.models.clear();
                    scene_inner.cpu_models.clear();
                    scene_inner.topology.clear();
                    scene_inner.toolpath_model = None;
                    scene_inner.stock_model = None;
                    scene_inner.highlight_model = None;
                    scene_inner.highlight_edges = None;
                    scene_inner.selected_face = None;
                    scene_inner.selected_loop = None;
                    scene_inner.selected_model_index = None;
                    scene_inner.loaded_filename = "model".to_string();
                    
                    // Reset Grid
                    let grid_mesh = create_grid_cpu_mesh(200.0);
                    let mut grid_mat = PhysicalMaterial::new_opaque(
                        &scene_inner.context,
                        &CpuMaterial {
                            albedo: Srgba::new_opaque(50, 50, 50),
                            roughness: 0.9,
                            metallic: 0.0,
                            ..Default::default()
                        },
                    );
                    scene_inner.grid_model = Some(Gm::new(Mesh::new(&scene_inner.context, &grid_mesh), grid_mat));
                }
            }
            
            ui.separator();
            ui.heading("Tools");
            if ui.button("Align Face to Bed (Z-Down)").clicked() {
                if let Ok(mut scene) = self.scene.lock() {
                     scene.0.align_selection_to_bed();
                }
            }
            
            ui.separator();
            ui.heading("Selection Mode");
            if let Ok(mut scene) = self.scene.lock() {
                ui.radio_value(&mut scene.0.selection_mode, SelectionMode::Face, "Face");
                ui.radio_value(&mut scene.0.selection_mode, SelectionMode::EdgeLoop, "Edge Loop");
            }
            
            ui.separator();
            ui.heading("Selection Debug");
            if let Ok(scene) = self.scene.lock() {
                ui.label(&scene.0.debug_info);

                if let Some(idx) = scene.0.selected_model_index {
                    ui.label(format!("Selected Model: {}", idx));
                    ui.label(format!("Selected Tris: {}", scene.0.selected_triangle_indices.len()));
                    if let Some(face) = &scene.0.selected_face {
                        let n = face.normal;
                        ui.label(format!("Face Normal: ({:.2}, {:.2}, {:.2})", n.x, n.y, n.z));
                        let angle_from_z = n.dot(vec3(0.0, 0.0, 1.0)).abs();
                        if angle_from_z < 0.3 {
                            ui.colored_label(egui::Color32::YELLOW, "Warning: Face is nearly vertical");
                        }
                        ui.label(format!("Boundary Loops: {}", face.boundary_loops.len()));
                    }
                } else {
                    ui.label("No Selection");
                }
            }
        });
        });

        // RIGHT PANEL - Toolpath Generation
        egui::SidePanel::right("right_panel").min_width(250.0).show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.heading("Toolpath Generation");
                ui.separator();
                
                if let Ok(mut scene) = self.scene.lock() {
                     // 1. Tool Library
                     ui.collapsing("🔧 Tool Library", |ui| {
                        // --- Tool List ---
                        let tool_count = scene.0.tool_library.tools.len();
                        egui::ScrollArea::vertical().max_height(140.0).show(ui, |ui| {
                            let mut clicked_idx: Option<usize> = None;
                            for (i, t) in scene.0.tool_library.tools.iter().enumerate() {
                                let selected = scene.0.selected_tool_index == Some(i);
                                let label = format!("T{} — {} (D{:.1})", t.tool_number, t.name, t.diameter);
                                if ui.selectable_label(selected, &label).clicked() {
                                    clicked_idx = Some(i);
                                }
                            }
                            if let Some(idx) = clicked_idx {
                                scene.0.selected_tool_index = Some(idx);
                                // Apply selected library tool to active tool
                                let lt = &scene.0.tool_library.tools[idx];
                                scene.0.tool = Tool::from(lt);
                            }
                        });

                        ui.separator();

                        // --- Tool Visualization ---
                        if let Some(idx) = scene.0.selected_tool_index {
                            if idx < tool_count {
                                let tool_ref = scene.0.tool_library.tools[idx].clone();
                                draw_tool_profile(ui, &tool_ref);
                            }
                        }

                        ui.separator();

                        // --- Action Buttons ---
                        ui.horizontal(|ui| {
                            if ui.button("Add").clicked() {
                                scene.0.tool_edit_buffer = LibraryTool {
                                    tool_number: scene.0.tool_library.next_tool_number(),
                                    ..LibraryTool::default()
                                };
                                scene.0.editing_existing_tool = None;
                                scene.0.show_tool_editor = true;
                            }
                            if scene.0.selected_tool_index.is_some() {
                                if ui.button("Edit").clicked() {
                                    let idx = scene.0.selected_tool_index.unwrap();
                                    if idx < tool_count {
                                        scene.0.tool_edit_buffer = scene.0.tool_library.tools[idx].clone();
                                        scene.0.editing_existing_tool = Some(idx);
                                        scene.0.show_tool_editor = true;
                                    }
                                }
                                if ui.button("Delete").clicked() {
                                    let idx = scene.0.selected_tool_index.unwrap();
                                    if idx < tool_count {
                                        scene.0.tool_library.tools.remove(idx);
                                        scene.0.tool_library.auto_save();
                                        if scene.0.tool_library.tools.is_empty() {
                                            scene.0.selected_tool_index = None;
                                        } else {
                                            scene.0.selected_tool_index = Some(idx.min(scene.0.tool_library.tools.len() - 1));
                                        }
                                    }
                                }
                            }
                        });

                        ui.horizontal(|ui| {
                            if ui.button("Import Tool").clicked() {
                                if let Some(path) = rfd::FileDialog::new()
                                    .add_filter("JSON Tool", &["json"])
                                    .pick_file()
                                {
                                    match ToolLibrary::import_tool(&path) {
                                        Ok(mut tool) => {
                                            tool.tool_number = scene.0.tool_library.next_tool_number();
                                            scene.0.tool_library.tools.push(tool);
                                            scene.0.tool_library.auto_save();
                                            scene.0.selected_tool_index = Some(scene.0.tool_library.tools.len() - 1);
                                            println!("Imported tool from {:?}", path);
                                        }
                                        Err(e) => println!("Import failed: {}", e),
                                    }
                                }
                            }
                            if scene.0.selected_tool_index.is_some() {
                                if ui.button("Export Tool").clicked() {
                                    let idx = scene.0.selected_tool_index.unwrap();
                                    if idx < scene.0.tool_library.tools.len() {
                                        let t = &scene.0.tool_library.tools[idx];
                                        let default_name = format!("{}.json", t.name.replace(' ', "_"));
                                        if let Some(path) = rfd::FileDialog::new()
                                            .set_file_name(default_name)
                                            .add_filter("JSON Tool", &["json"])
                                            .save_file()
                                        {
                                            match ToolLibrary::export_tool(t, &path) {
                                                Ok(_) => println!("Exported tool to {:?}", path),
                                                Err(e) => println!("Export failed: {}", e),
                                            }
                                        }
                                    }
                                }
                            }
                        });

                        ui.horizontal(|ui| {
                            if ui.button("Export Library").clicked() {
                                if let Some(path) = rfd::FileDialog::new()
                                    .set_file_name("tool_library.json")
                                    .add_filter("JSON Library", &["json"])
                                    .save_file()
                                {
                                    match scene.0.tool_library.save(&path) {
                                        Ok(_) => println!("Library exported to {:?}", path),
                                        Err(e) => println!("Library export failed: {}", e),
                                    }
                                }
                            }
                            if ui.button("Import Library").clicked() {
                                if let Some(path) = rfd::FileDialog::new()
                                    .add_filter("JSON Library", &["json"])
                                    .pick_file()
                                {
                                    match ToolLibrary::load(&path) {
                                        Ok(lib) => {
                                            scene.0.tool_library = lib;
                                            scene.0.tool_library.auto_save();
                                            scene.0.selected_tool_index = if scene.0.tool_library.tools.is_empty() { None } else { Some(0) };
                                            println!("Library imported from {:?}", path);
                                        }
                                        Err(e) => println!("Library import failed: {}", e),
                                    }
                                }
                            }
                        });

                        // --- Inline Tool Editor ---
                        if scene.0.show_tool_editor {
                            ui.separator();
                            let title = if scene.0.editing_existing_tool.is_some() { "Edit Tool" } else { "New Tool" };
                            ui.heading(title);

                            ui.horizontal(|ui| {
                                ui.label("Name:");
                                ui.text_edit_singleline(&mut scene.0.tool_edit_buffer.name);
                            });
                            ui.add(egui::DragValue::new(&mut scene.0.tool_edit_buffer.tool_number).speed(1.0).prefix("Tool #: "));

                            egui::ComboBox::from_label("Type")
                                .selected_text(scene.0.tool_edit_buffer.tool_type.label())
                                .show_ui(ui, |ui| {
                                    for tt in ToolType::all() {
                                        ui.selectable_value(&mut scene.0.tool_edit_buffer.tool_type, tt.clone(), tt.label());
                                    }
                                });

                            ui.add(egui::DragValue::new(&mut scene.0.tool_edit_buffer.diameter).speed(0.1).prefix("Diameter: ").suffix(" mm"));
                            ui.add(egui::DragValue::new(&mut scene.0.tool_edit_buffer.corner_radius).speed(0.1).prefix("Corner Rad: ").suffix(" mm"));
                            ui.add(egui::DragValue::new(&mut scene.0.tool_edit_buffer.flute_length).speed(1.0).prefix("Flute Len: ").suffix(" mm"));
                            ui.add(egui::DragValue::new(&mut scene.0.tool_edit_buffer.num_flutes).speed(1.0).prefix("Flutes: "));
                            ui.add(egui::DragValue::new(&mut scene.0.tool_edit_buffer.shank_diameter).speed(0.1).prefix("Shank Dia: ").suffix(" mm"));
                            ui.add(egui::DragValue::new(&mut scene.0.tool_edit_buffer.overall_length).speed(1.0).prefix("Overall Len: ").suffix(" mm"));

                            // Preview of edited tool
                            let preview = scene.0.tool_edit_buffer.clone();
                            draw_tool_profile(ui, &preview);

                            ui.horizontal(|ui| {
                                if ui.button("Save").clicked() {
                                    let saved_tool = scene.0.tool_edit_buffer.clone();
                                    if let Some(edit_idx) = scene.0.editing_existing_tool {
                                        scene.0.tool_library.tools[edit_idx] = saved_tool;
                                        scene.0.selected_tool_index = Some(edit_idx);
                                    } else {
                                        scene.0.tool_library.tools.push(saved_tool);
                                        scene.0.selected_tool_index = Some(scene.0.tool_library.tools.len() - 1);
                                    }
                                    scene.0.tool_library.auto_save();
                                    // Apply to active tool
                                    let idx = scene.0.selected_tool_index.unwrap();
                                    scene.0.tool = Tool::from(&scene.0.tool_library.tools[idx]);
                                    scene.0.show_tool_editor = false;
                                }
                                if ui.button("Cancel").clicked() {
                                    scene.0.show_tool_editor = false;
                                }
                            });
                        }
                     });
                     
                     ui.separator();
                     
                     // 2. Cutting Parameters
                     ui.collapsing("Cutting Parameters", |ui| {
                        ui.add(egui::DragValue::new(&mut scene.0.cut_params.spindle_speed).speed(100.0).prefix("Speed: ").suffix(" RPM"));
                        ui.add(egui::DragValue::new(&mut scene.0.cut_params.feed_rate).speed(10.0).prefix("Feed: ").suffix(" mm/min"));
                        ui.add(egui::DragValue::new(&mut scene.0.cut_params.plunge_rate).speed(10.0).prefix("Plunge: ").suffix(" mm/min"));
                        ui.add(egui::DragValue::new(&mut scene.0.cut_params.entry_feed_rate).speed(10.0).prefix("Entry: ").suffix(" mm/min"));
                        ui.add(egui::DragValue::new(&mut scene.0.cut_params.stepover).speed(0.05).prefix("Stepover (0-1): "));
                        ui.add(egui::Slider::new(&mut scene.0.cut_params.depth_of_cut, 0.1..=10.0).text("Depth of Cut"));
                    
                    ui.separator();
                    ui.label("Path Optimization");
                    ui.add(egui::Slider::new(&mut scene.0.filter_tolerance, 0.0..=1.0).text("Filter Tolerance").custom_formatter(|x, _| format!("{:.2} mm", x)));
                    ui.add(egui::Slider::new(&mut scene.0.smoothing_tolerance, 0.0..=1.0).text("Smoothing").custom_formatter(|x, _| format!("{:.2} mm", x)));
                });

                     ui.separator();
                     ui.separator();
                     ui.heading("Depth Settings");
                     ui.horizontal(|ui| {
                         ui.label("Start Z:");
                         ui.add(egui::DragValue::new(&mut scene.0.cam_start_z).speed(0.1));
                     });
                     ui.horizontal(|ui| {
                         ui.label("End Z:");
                         ui.add(egui::DragValue::new(&mut scene.0.cam_end_z).speed(0.1));
                     });
                     
                     // Auto Z-Depth Logic
                     if ui.button("Auto Z-Depth (From Selection)").clicked() {
                         let mut min_z = f32::INFINITY;
                         let mut max_z = f32::NEG_INFINITY;
                         let mut found = false;

                         // Helper to update bounds
                         let mut update = |z: f32| {
                             if z < min_z { min_z = z; }
                             if z > max_z { max_z = z; }
                             found = true;
                         };

                         // Check Selection
                         if let Some(loop_pts) = &scene.0.selected_loop {
                             for p in loop_pts { update(p.z as f32); }
                         } else if let Some(face) = &scene.0.selected_face {
                             update(face.bounds.min().z);
                             update(face.bounds.max().z);
                         }

                         if found {
                             if scene.0.strategy == ToolpathStrategy::Facing {
                                 // Facing: Start Z = stock top, End Z = selected face
                                 // The face is the target surface we want to cut down to
                                 if let Some(stock) = scene.0.stock_aabb {
                                     scene.0.cam_start_z = stock.max().z;
                                 } else {
                                     scene.0.cam_start_z = max_z + 5.0; // fallback
                                 }
                                 // End Z at the face (use max_z for flat faces, min_z for angled)
                                 scene.0.cam_end_z = min_z;
                                 println!("Facing Auto Z: start={:.2} (stock top) end={:.2} (face)", scene.0.cam_start_z, scene.0.cam_end_z);
                             } else {
                                 // Other strategies: Start at top of selection, end at bottom
                                 scene.0.cam_start_z = max_z;
                                 scene.0.cam_end_z = min_z;
                                 println!("Auto Z: start={:.2} end={:.2}", scene.0.cam_start_z, scene.0.cam_end_z);
                             }

                             // Safety: Ensure we aren't plunging 50mm in one go.
                             if scene.0.cut_params.depth_of_cut > 5.0 {
                                 println!("Auto-adjusting Depth of Cut to safe default (1.0mm) to prevent full-length plunge.");
                                 scene.0.cut_params.depth_of_cut = 1.0;
                             }
                         } else {
                             println!("No selection for Auto Z-Depth.");
                         }
                     }

                     ui.separator();
                     ui.heading("Generation");
                     
                     egui::ComboBox::from_label("Strategy")
                        .selected_text(format!("{:?}", scene.0.strategy))
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut scene.0.strategy, ToolpathStrategy::Facing, "Facing");
                            ui.selectable_value(&mut scene.0.strategy, ToolpathStrategy::Pocketing, "Pocketing");
                            ui.selectable_value(&mut scene.0.strategy, ToolpathStrategy::Contour, "Contour");
                            ui.selectable_value(&mut scene.0.strategy, ToolpathStrategy::Adaptive, "Adaptive");
                        });
                        
                     if scene.0.strategy == ToolpathStrategy::Facing {
                         ui.label("Facing Mode:");
                         ui.radio_value(&mut scene.0.facing_mode, FacingMode::RoughClearing, "Rough Clearing");
                         ui.radio_value(&mut scene.0.facing_mode, FacingMode::SurfaceFinish, "Surface Finish");
                     }

                     if scene.0.strategy == ToolpathStrategy::Contour {
                         ui.horizontal(|ui| {
                             ui.label("Side:");
                             ui.radio_value(&mut scene.0.contour_side, ContourSide::Inside, "Inside");
                             ui.radio_value(&mut scene.0.contour_side, ContourSide::Outside, "Outside");
                         });
                     }

                     if scene.0.strategy == ToolpathStrategy::Pocketing || scene.0.strategy == ToolpathStrategy::Adaptive {
                         ui.label("Pocket Mode:");
                         ui.radio_value(&mut scene.0.pocket_mode, PocketMode::ClearInside, "Clear Inside");
                         ui.radio_value(&mut scene.0.pocket_mode, PocketMode::ClearOutside, "Clear Outside");
                         ui.radio_value(&mut scene.0.pocket_mode, PocketMode::ContourOnly, "Contour Only");
                     }

                     ui.separator();
                     ui.label("Entry Strategy:");
                     ui.radio_value(&mut scene.0.entry_strategy, EntryStrategy::Helix, "Helix");
                     ui.radio_value(&mut scene.0.entry_strategy, EntryStrategy::Ramp, "Ramp");
                     ui.radio_value(&mut scene.0.entry_strategy, EntryStrategy::Plunge, "Plunge (Direct)");
                     ui.add(egui::Slider::new(&mut scene.0.ramp_angle, 0.5..=15.0).text("Ramp Angle (deg)"));

                     ui.separator();
                     ui.label("Stock to Leave:");
                     ui.add(egui::DragValue::new(&mut scene.0.radial_stock).speed(0.01).prefix("Radial: ").suffix(" mm").clamp_range(0.0..=5.0));
                     ui.add(egui::DragValue::new(&mut scene.0.axial_stock).speed(0.01).prefix("Axial: ").suffix(" mm").clamp_range(0.0..=5.0));
                     ui.checkbox(&mut scene.0.finishing_pass, "Finishing Pass");
                        
                     if ui.button("Generate Toolpath").clicked() {
                        let mut moves = Vec::new();

                        let get_target_loops = |scene: &Scene| -> Vec<Vec<Vec3>> {
                            if let Some(loop_pts) = &scene.selected_loop {
                                vec![loop_pts.clone()]
                            } else if let Some(face) = &scene.selected_face {
                                if let Some(model_idx) = scene.selected_model_index {
                                     if let Some(cpu_mesh) = scene.cpu_models.get(model_idx) {
                                         if let Some(topo) = scene.topology.get(model_idx) {
                                             return topo.get_boundary_loops(cpu_mesh, &face.triangle_indices);
                                         }
                                     }
                                }
                                Vec::new()
                            } else {
                                Vec::new()
                            }
                        };

                        let face_normal = scene.0.selected_face.as_ref().map(|f| f.normal);

                        match scene.0.strategy {
                            ToolpathStrategy::Facing => {
                                if let Some(stock) = scene.0.stock_aabb {
                                     let face_loops = get_target_loops(&scene.0);
                                     println!("Facing ({:?}): stock_top={:.2} start_z={:.2} end_z={:.2} doc={:.2} loops={}",
                                         scene.0.facing_mode, stock.max().z, scene.0.cam_start_z, scene.0.cam_end_z,
                                         scene.0.cut_params.depth_of_cut, face_loops.len());
                                     moves = crate::toolpath::generate_facing(
                                         &stock,
                                         &scene.0.tool,
                                         &scene.0.cut_params,
                                         scene.0.cam_start_z,
                                         scene.0.cam_end_z,
                                         scene.0.entry_strategy,
                                         scene.0.ramp_angle,
                                         scene.0.facing_mode,
                                         &face_loops,
                                     );
                                } else {
                                    println!("Facing requires stock to be defined. Generate stock first.");
                                }
                            },
                            ToolpathStrategy::Pocketing => {
                                let loops = get_target_loops(&scene.0);
                                if !loops.is_empty() {
                                     moves = crate::toolpath::generate_pocket(
                                         &loops,
                                         &scene.0.tool,
                                         &scene.0.cut_params,
                                         scene.0.cam_start_z,
                                         scene.0.cam_end_z,
                                         scene.0.filter_tolerance,
                                         scene.0.smoothing_tolerance,
                                         face_normal,
                                         scene.0.pocket_mode,
                                         scene.0.entry_strategy,
                                         scene.0.ramp_angle,
                                         scene.0.radial_stock,
                                         scene.0.axial_stock,
                                         scene.0.finishing_pass,
                                     );
                                } else {
                                    println!("Please select a face or loop for Pocketing");
                                }
                            },
                            ToolpathStrategy::Contour => {
                                let loops = get_target_loops(&scene.0);
                                moves = crate::toolpath::generate_contour(
                                    &loops,
                                    &scene.0.tool,
                                    &scene.0.cut_params,
                                    scene.0.contour_side,
                                    scene.0.cam_start_z,
                                    scene.0.cam_end_z,
                                    scene.0.filter_tolerance,
                                    scene.0.smoothing_tolerance,
                                    face_normal,
                                    scene.0.entry_strategy,
                                    scene.0.ramp_angle,
                                    scene.0.radial_stock,
                                    scene.0.finishing_pass,
                                );
                            },
                            ToolpathStrategy::Adaptive => {
                                let loops = get_target_loops(&scene.0);
                                moves = crate::toolpath::generate_adaptive(
                                    &loops,
                                    &scene.0.tool,
                                    &scene.0.cut_params,
                                    scene.0.cam_start_z,
                                    scene.0.cam_end_z,
                                    scene.0.filter_tolerance,
                                    scene.0.smoothing_tolerance,
                                    face_normal,
                                    scene.0.pocket_mode,
                                    scene.0.entry_strategy,
                                    scene.0.ramp_angle,
                                    scene.0.radial_stock,
                                    scene.0.axial_stock,
                                    scene.0.finishing_pass,
                                );
                            },
                        }
                        
                        // Store for Export
                        scene.0.last_toolpath_moves = moves.clone();
                        
                        println!("Generated {} moves", moves.len());
                        
                        if !moves.is_empty() {
                             // let mesh = create_path_mesh(&points); // Old way
                             let mesh = create_colored_path_mesh(&moves);
                             let mut mat = PhysicalMaterial::new_opaque(
                                &scene.0.context,
                                &CpuMaterial {
                                    albedo: Srgba::WHITE, // Use Vertex Colors
                                    roughness: 1.0,
                                    metallic: 0.0,
                                    emissive: Srgba::new_opaque(0, 0, 0), // No global emissive
                                    ..Default::default()
                                }
                             );
                             mat.render_states.cull = Cull::None;
                             
                             scene.0.toolpath_model = Some(Gm::new(Mesh::new(&scene.0.context, &mesh), mat));
                        }
                    }
                    
                    if ui.button("Clear Toolpath").clicked() {
                        scene.0.toolpath_model = None;
                    }
                    
                    if ui.button("Export G-Code").clicked() {
                         if !scene.0.last_toolpath_moves.is_empty() {
                             let gcode = crate::toolpath::generate_gcode(&scene.0.last_toolpath_moves, &scene.0.cut_params, &scene.0.tool, scene.0.wcs_origin);
                             
                             let default_name = format!("{}_{}.nc", scene.0.loaded_filename, scene.0.strategy_name());
                             if let Some(path) = rfd::FileDialog::new().set_file_name(default_name).save_file() {
                                 use std::io::Write;
                                 if let Ok(mut file) = std::fs::File::create(path) {
                                     let _ = file.write_all(gcode.as_bytes());
                                     println!("Exported G-Code successfully.");
                                 }
                             }
                         } else {
                             println!("No toolpath to export. Generate one first.");
                         }
                    }
                }
            });
        });

        egui::CentralPanel::default().frame(egui::Frame::canvas(&ctx.style())).show(ctx, |ui| {
            let rect = ui.available_rect_before_wrap();
            // println!("CentralPanel Rect: {:?}", rect);
            let response = ui.allocate_rect(rect, egui::Sense::hover());
            let hovered = response.hovered();
            
            let scene_ref = self.scene.clone();
            
            // Handle events
            {
                if let Ok(mut scene) = self.scene.lock() {
                    let scene_inner = &mut scene.0;
                    
                    if ui.input(|i| i.pointer.primary_clicked()) && hovered {
                        if let Some(pos) = ui.input(|i| i.pointer.hover_pos()) {
                            let u = (pos.x - rect.min.x) / rect.width();
                            let v = (pos.y - rect.min.y) / rect.height();
                            scene_inner.pick((u, v));
                        }
                    }
                    
                    scene_inner.control.update(&mut scene_inner.camera, ui, rect);
                }
            }

            let callback = egui::PaintCallback {
                rect,
                callback: std::sync::Arc::new(eframe::egui_glow::CallbackFn::new(move |info, _painter| {
                    if let Ok(mut scene) = scene_ref.lock() {
                        let px_per_point = info.pixels_per_point;
                        let x = (rect.min.x * px_per_point) as i32;
                        let width = (rect.width() * px_per_point) as u32;
                        let height = (rect.height() * px_per_point) as u32;
                        
                        let window_height = info.viewport.height() as i32;
                        let y = window_height - (rect.max.y * px_per_point) as i32;
                        
                        let viewport = Viewport { x, y, width, height };
                        scene.0.render(viewport);
                    }
                })),
            };
            
            ui.painter().add(callback);
        });
        
        ctx.request_repaint();
    }
}
