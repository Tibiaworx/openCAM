use three_d::*;
use cavalier_contours::polyline::{Polyline, PlineVertex, PlineSource, PlineSourceMut};
use cavalier_contours::shape_algorithms::{Shape, ShapeOffsetOptions};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tool {
    pub diameter: f32,
    pub corner_radius: f32, 
    pub length: f32,
    pub num_flutes: u32,
}

impl Default for Tool {
    fn default() -> Self {
        Self {
            diameter: 6.0, 
            corner_radius: 0.0,
            length: 50.0,
            num_flutes: 4,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CuttingParameters {
    pub spindle_speed: f32, 
    pub feed_rate: f32,     
    pub plunge_rate: f32,  
    pub stepover: f32,      
    pub depth_of_cut: f32, 
}

impl Default for CuttingParameters {
    fn default() -> Self {
        Self {
            spindle_speed: 10000.0,
            feed_rate: 1000.0,
            plunge_rate: 300.0,
            stepover: 0.4, 
            depth_of_cut: 1.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ToolpathStrategy {
    Facing,
    Pocketing,
    Contour,
    Adaptive,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ContourSide {
    Inside,
    Outside,
}


#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToolpathMove {
    pub from: Vec3,
    pub to: Vec3,
    pub is_rapid: bool,
}

// Chaikin's Algorithm for Corner Cutting (Smoothing)
// Iterations: 1 = 45 deg chamfer, 2+ = Rounding
fn smooth_path(points: &[Vec3], iterations: usize, closed: bool) -> Vec<Vec3> {
    if points.len() < 3 || iterations == 0 {
        return points.to_vec();
    }
    
    let mut current = points.to_vec();
    
    for _ in 0..iterations {
        let mut next = Vec::with_capacity(current.len() * 2);
        let count = current.len();
        
        let limit = if closed { count } else { count - 1 };
        
        for i in 0..limit {
            let p0 = current[i];
            let p1 = current[(i + 1) % count];
            
            // 25% and 75% along the segment
            let q = p0 * 0.75 + p1 * 0.25;
            let r = p0 * 0.25 + p1 * 0.75;
            
            next.push(q);
            next.push(r);
        }
        
        if !closed {
            // Keep endpoints
            next.insert(0, current[0]);
            next.push(*current.last().unwrap());
        }
        
        current = next;
    }
    
    current
}

pub fn generate_facing(
    aabb: &AxisAlignedBoundingBox,
    tool: &Tool,
    params: &CuttingParameters,
) -> Vec<ToolpathMove> {
    // Placeholder for consistency
    Vec::new()
}

// Helper function for winding logic
fn poly_contains_point(poly: &Polyline, pt: cavalier_contours::core::math::Vector2) -> bool {
    let mut intersections = 0;
    let count = poly.vertex_count();
    if count < 2 { return false; }

    for i in 0..count {
        let p1 = poly.at(i).pos();
        let p2 = poly.at((i + 1) % count).pos();

        if ((p1.y <= pt.y && p2.y > pt.y) || (p1.y > pt.y && p2.y <= pt.y)) &&
           (pt.x < (p2.x - p1.x) * (pt.y - p1.y) / (p2.y - p1.y) + p1.x) {
            intersections += 1;
        }
    }
    intersections % 2 == 1
}

pub fn generate_pocket(
    boundary_loops: &Vec<Vec<Vec3>>, // Multi-loop support
    tool: &Tool,
    params: &CuttingParameters,
    start_z: f32,
    end_z: f32,
    filter_tolerance: f32,
    smoothing_tolerance: f32,
) -> Vec<ToolpathMove> {
    let mut moves = Vec::new();
    println!("--- Generate Pocket Start ---");
    println!("Boundary Loops: {}", boundary_loops.len());
    println!("Params: StartZ={}, EndZ={}, DepthCut={}", start_z, end_z, params.depth_of_cut);
    println!("Tool: Dia={}", tool.diameter);
    
    let tool_radius = tool.diameter as f64 * 0.5;
    
    // Convert inputs to Polyline
    let mut pattern_contours = Vec::new();
    for loop_pts in boundary_loops {
        println!("  Loop with {} points", loop_pts.len());
        let mut poly = Polyline::new();
        for p in loop_pts { poly.add_vertex(PlineVertex::new(p.x as f64, p.y as f64, 0.0)); }
        poly.set_is_closed(true);
        pattern_contours.push(poly);
    }
    
    // Smoothing
    if smoothing_tolerance > 0.001 {
         println!("Applying smoothing: {}", smoothing_tolerance);
         let mut smoothed_contours = Vec::new();
         for p in &pattern_contours {
             // Use 1-arg parallel_offset (CavalierContours 0.7+)
             let eroded = p.parallel_offset(-smoothing_tolerance as f64);
             for e_poly in eroded {
                 let dilated = e_poly.parallel_offset(smoothing_tolerance as f64);
                 for d_poly in dilated {
                      let eroded2 = d_poly.parallel_offset(-smoothing_tolerance as f64); // Extra pass
                      smoothed_contours.extend(eroded2);
                 }
             }
         }
         if !smoothed_contours.is_empty() { pattern_contours = smoothed_contours; }
    }

    if pattern_contours.is_empty() { 
        println!("No contours after conversion/smoothing.");
        return moves; 
    }
    
    // Winding Logic
    pattern_contours.sort_by(|a, b| b.area().abs().partial_cmp(&a.area().abs()).unwrap_or(std::cmp::Ordering::Equal));
    
    let mut hierarchy: Vec<(Polyline, usize)> = Vec::new();
    for p in &pattern_contours {
        let mut level = 0;
        if p.vertex_count() > 0 {
             let test_pt = p.at(0).pos();
             for (parent, _) in &hierarchy {
                 if poly_contains_point(parent, test_pt) { level += 1; }
             }
        }
        hierarchy.push((p.clone(), level));
    }
    
    let mut resolved_contours = Vec::new();
    for (mut p, level) in hierarchy {
        let area = p.area();
        let should_be_ccw = level % 2 == 0;
        if should_be_ccw && area < 0.0 { p.invert_direction_mut(); }
        else if !should_be_ccw && area > 0.0 { p.invert_direction_mut(); }
        resolved_contours.push(p);
    }
    
    let mut current_shape = Shape::from_plines(resolved_contours);
    let mut stepover_dist = tool.diameter as f64 * params.stepover as f64;
    if stepover_dist < 0.001 { stepover_dist = 0.001; }
    
    println!("Applying Tool Radius Offset: -{}", tool_radius);
    current_shape = current_shape.parallel_offset(-tool_radius, ShapeOffsetOptions::default());
    
    if current_shape.ccw_plines.is_empty() && current_shape.cw_plines.is_empty() {
        println!("Shape empty after tool radius offset. Tool might be too big for pocket.");
    }
    
    let mut pocket_passes: Vec<Vec<Polyline>> = Vec::new();
    let mut iterations = 0;
    
    // Fix: Stepover should be negative to shrink inward
    let step_offset = -stepover_dist;
    
    loop {
        if (current_shape.ccw_plines.is_empty() && current_shape.cw_plines.is_empty()) || iterations >= 100 {
            break;
        }
        
        // Collect properties *before* offsetting for the next pass
        let mut next_pass = Vec::new();
        for ip in &current_shape.ccw_plines { next_pass.push(ip.polyline.clone()); }
        for ip in &current_shape.cw_plines { next_pass.push(ip.polyline.clone()); }
        
        if next_pass.is_empty() { break; }
        
        println!("Pass {}: {} contours", iterations, next_pass.len());

        // Shortest Path Linking
        let mut remaining = next_pass;
        let mut ordered_pass = Vec::new();
        let mut current_head = if let Some(last_pass) = pocket_passes.last() {
            if let Some(last_poly) = last_pass.last() {
                let vc = last_poly.vertex_count();
                if vc > 0 { last_poly.at(vc-1).pos() } else { cavalier_contours::core::math::Vector2::new(0.0,0.0) }
            } else { cavalier_contours::core::math::Vector2::new(0.0,0.0) }
        } else { cavalier_contours::core::math::Vector2::new(0.0,0.0) };

        while !remaining.is_empty() {
             let mut best_idx = 0;
             let mut min_dist_sq = f64::INFINITY;
             for (i, p) in remaining.iter().enumerate() {
                 let vc = p.vertex_count();
                 if vc == 0 { continue; }
                 let start = p.at(0).pos();
                 let d2 = (start.x - current_head.x).powi(2) + (start.y - current_head.y).powi(2);
                 if d2 < min_dist_sq { min_dist_sq = d2; best_idx = i; }
             }
             if best_idx < remaining.len() {
                 let p = remaining.remove(best_idx);
                 let vc = p.vertex_count();
                 if vc > 0 { current_head = p.at(vc-1).pos(); }
                 ordered_pass.push(p);
             } else { break; }
        }
        
        pocket_passes.push(ordered_pass);
        
        // Offset for next pass
        current_shape = current_shape.parallel_offset(step_offset, ShapeOffsetOptions::default()); 
        iterations += 1;
    }
    
    println!("Total Pocket Passes (Layers): {}", pocket_passes.len());
    
    let total_depth = (start_z - end_z).abs();
    let depth_cut = params.depth_of_cut.abs();
    if total_depth < 0.001 { 
        println!("Total depth is near zero: {}. Returning empty.", total_depth);
        return moves; 
    }
    println!("Generating {} z-passes", (total_depth / depth_cut).ceil() as i32);
    
    let num_passes = (total_depth / depth_cut).ceil() as i32;
    let safe_rapid_z = start_z + 5.0; 
    let mut cursor = vec3(0.0, 0.0, safe_rapid_z); 
    
    for i in 1..=num_passes {
        let z = start_z - (i as f32 * depth_cut).min(total_depth);
        
        for pass_layer in &pocket_passes {
            for poly in pass_layer {
                let count = poly.vertex_count();
                if count < 2 { continue; }
                
                let mut poly_pts = Vec::new();
                for j in 0..count {
                     let v = poly.at(j).pos();
                     poly_pts.push(vec3(v.x as f32, v.y as f32, z));
                }
                if poly.is_closed() {
                     let v0 = poly.at(0).pos();
                     poly_pts.push(vec3(v0.x as f32, v0.y as f32, z));
                }
                if poly_pts.is_empty() { continue; }

                let start_pt = poly_pts[0];
                let start_rapid_pt = vec3(start_pt.x, start_pt.y, safe_rapid_z);
                
                if (cursor - start_rapid_pt).magnitude() > 0.001 {
                     moves.push(ToolpathMove { from: cursor, to: start_rapid_pt, is_rapid: true });
                     cursor = start_rapid_pt;
                }
                
                let plunge_bottom = vec3(start_pt.x, start_pt.y, z);
                moves.push(ToolpathMove { from: cursor, to: plunge_bottom, is_rapid: false });
                cursor = plunge_bottom;
                
                for next_pt in poly_pts.iter().skip(1) { 
                    moves.push(ToolpathMove { from: cursor, to: *next_pt, is_rapid: false });
                    cursor = *next_pt;
                }
                
                let retract_pt = vec3(cursor.x, cursor.y, safe_rapid_z);
                moves.push(ToolpathMove { from: cursor, to: retract_pt, is_rapid: true });
                cursor = retract_pt;
            }
        }
    }
    
    moves
}

pub fn generate_contour(
    loops: &[Vec<Vec3>],
    tool: &Tool,
    params: &CuttingParameters,
    side: ContourSide,
    start_z: f32,
    end_z: f32,
    filter_tolerance: f32,
    smoothing_tolerance: f32,
) -> Vec<ToolpathMove> {
    let mut moves = Vec::new();

    let mut pattern_contours = Vec::new();
    for loop_pts in loops {
         if loop_pts.len() < 3 { continue; }
         let mut poly = Polyline::new();
         for p in loop_pts { poly.add_vertex(PlineVertex::new(p.x as f64, p.y as f64, 0.0)); }
         poly.set_is_closed(true);
         pattern_contours.push(poly);
    }
    
    if smoothing_tolerance > 0.001 {
        let mut smoothed_contours = Vec::new();
        for poly in pattern_contours {
            let dilated = poly.parallel_offset(smoothing_tolerance as f64);
            for d_poly in dilated {
                 let eroded = d_poly.parallel_offset(-smoothing_tolerance as f64);
                 smoothed_contours.extend(eroded);
            }
        }
        pattern_contours = smoothed_contours;
    }

    if pattern_contours.is_empty() { return moves; }
    
    let offset_val = match side {
        ContourSide::Inside => -(tool.diameter as f64 * 0.5),
        ContourSide::Outside => tool.diameter as f64 * 0.5,
    };
    
    if !pattern_contours.is_empty() {
        let mut largest_idx = 0;
        let mut max_area = -1.0;
        for (i, p) in pattern_contours.iter().enumerate() {
            let a = p.area().abs();
            if a > max_area { max_area = a; largest_idx = i; }
        }
        for (i, p) in pattern_contours.iter_mut().enumerate() {
            let area = p.area();
            if i == largest_idx {
                if area < 0.0 { p.invert_direction_mut(); }
            } else {
                if area > 0.0 { p.invert_direction_mut(); }
            }
        }
    }

    let shape = Shape::from_plines(pattern_contours);
    let offset_shape = shape.parallel_offset(offset_val, ShapeOffsetOptions::default());
    
    let mut final_contours = Vec::new();
    for ip in offset_shape.ccw_plines { final_contours.push(ip.polyline); }
    for ip in offset_shape.cw_plines { final_contours.push(ip.polyline); }
    
    let mut smoothed_loops = Vec::new();
    for l in final_contours {
        let count = l.vertex_count();
        if count < 2 { continue; }
        
        // BBox Check not shown here but implied
        // Convert to points
        let mut loop_pts = Vec::new();
        for j in 0..count {
            let v = l.at(j);
            loop_pts.push(vec3(v.x as f32, v.y as f32, 0.0));
        }
        smoothed_loops.push(smooth_path(&loop_pts, 2, true));
    }

    let total_depth = (start_z - end_z).abs();
    let depth_cut = params.depth_of_cut.abs();
    let num_passes = (total_depth / depth_cut).ceil() as i32;
    let safe_rapid_z = start_z + 5.0;
    let mut cursor = vec3(0.0, 0.0, safe_rapid_z);

    for loop_pts in &smoothed_loops {
        if loop_pts.len() < 3 { continue; }
        // Filter tiny loops omitted for brevity
        
        let first = loop_pts[0];
        let start_rapid_pt = vec3(first.x, first.y, safe_rapid_z);
        
        if (cursor - start_rapid_pt).magnitude() > 0.001 {
             moves.push(ToolpathMove { from: cursor, to: start_rapid_pt, is_rapid: true });
             cursor = start_rapid_pt;
        }
        
        for i in 1..=num_passes {
            let mut z = start_z - (i as f32) * depth_cut;
            if z < end_z { z = end_z; }
            
            let plunge_bottom = vec3(first.x, first.y, z);
            moves.push(ToolpathMove { from: cursor, to: plunge_bottom, is_rapid: false });
            cursor = plunge_bottom;
            
            for v in loop_pts {
                moves.push(ToolpathMove { from: cursor, to: vec3(v.x, v.y, z), is_rapid: false });
                cursor = vec3(v.x, v.y, z);
            }
            moves.push(ToolpathMove { from: cursor, to: vec3(first.x, first.y, z), is_rapid: false }); // Close
            cursor = vec3(first.x, first.y, z);
        }
        
        let retract_pt = vec3(first.x, first.y, safe_rapid_z);
        moves.push(ToolpathMove { from: cursor, to: retract_pt, is_rapid: true });
        cursor = retract_pt;
    }

    moves
}

pub fn generate_adaptive(
    boundary_loops: &Vec<Vec<Vec3>>, // Multi-loop support
    tool: &Tool,
    params: &CuttingParameters,
    start_z: f32,
    end_z: f32,
    filter_tolerance: f32,
    smoothing_tolerance: f32,
) -> Vec<ToolpathMove> {
    generate_pocket(boundary_loops, tool, params, start_z, end_z, filter_tolerance, smoothing_tolerance)
}



pub fn generate_gcode(
    moves: &[ToolpathMove],
    params: &CuttingParameters,
    tool: &Tool,
    wcs_origin: Vec3,
) -> String {
    let mut gcode = String::new();
    
    // Header
    gcode.push_str("%\n");
    gcode.push_str(&format!("(Tool: Diameter={}mm)\n", tool.diameter));
    gcode.push_str("G21 G90 G17 G40 G49 G80\n"); // Units: mm, Absolute, Plane XY
    gcode.push_str("G54\n"); // WCS 1
    gcode.push_str(&format!("S{:.0} M3\n", params.spindle_speed)); // Spindle Start
    
    let mut current_pos = Vec3::new(0.0, 0.0, 10.0); // Assume starts at home/safe
    let mut last_feed = 0.0;
    
    for (i, mov) in moves.iter().enumerate() {
        let target_pos = mov.to - wcs_origin;
        
        let mut line = String::new();
        if mov.is_rapid {
            line.push_str("G0");
        } else {
            line.push_str("G1");
        }
        
        let dx = (target_pos.x - current_pos.x).abs() > 0.0001;
        let dy = (target_pos.y - current_pos.y).abs() > 0.0001;
        let dz = (target_pos.z - current_pos.z).abs() > 0.0001;
        
        if dx || dy {
            line.push_str(&format!(" X{:.4} Y{:.4}", target_pos.x, target_pos.y));
        }
        if dz {
            line.push_str(&format!(" Z{:.4}", target_pos.z));
        }
        
        if !mov.is_rapid {
            let is_plunge = dz && !dx && !dy && (target_pos.z < current_pos.z);
            let target_feed = if is_plunge { params.plunge_rate } else { params.feed_rate };
            
            if (target_feed - last_feed).abs() > 0.1 {
                line.push_str(&format!(" F{:.0}", target_feed));
                last_feed = target_feed;
            }
        }
        
        if dx || dy || dz {
            line.push_str("\n");
            gcode.push_str(&line);
            current_pos = target_pos;
        }
    }
    
    // Footer
    gcode.push_str("M5\n");
    gcode.push_str("M30\n");
    gcode.push_str("%\n");

    gcode
}

