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
    pub entry_feed_rate: f32,
    pub stepover: f32,
    pub depth_of_cut: f32,
}

impl Default for CuttingParameters {
    fn default() -> Self {
        Self {
            spindle_speed: 10000.0,
            feed_rate: 1000.0,
            plunge_rate: 300.0,
            entry_feed_rate: 500.0,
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
pub enum PocketMode {
    ClearInside,
    ClearOutside,
    ContourOnly,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EntryStrategy {
    Plunge,
    Ramp,
    Helix,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FacingMode {
    /// Rough clearing: zigzag from stock top down to target Z, removing bulk material
    RoughClearing,
    /// Surface finish: single-pass zigzag at exact target Z with fine stepover
    SurfaceFinish,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToolpathMove {
    pub from: Vec3,
    pub to: Vec3,
    pub is_rapid: bool,
    pub is_entry: bool,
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
    stock: &AxisAlignedBoundingBox,
    tool: &Tool,
    params: &CuttingParameters,
    start_z: f32,
    end_z: f32,
    entry: EntryStrategy,
    ramp_angle: f32,
    mode: FacingMode,
    boundary_loops: &[Vec<Vec3>],
) -> Vec<ToolpathMove> {
    let mut moves = Vec::new();

    let stock_min = stock.min();
    let stock_max = stock.max();

    let tool_r = tool.diameter * 0.5;
    let depth_of_cut = params.depth_of_cut.max(0.05);
    let safe_z = stock_max.z + 5.0;

    let total_depth = (start_z - end_z).max(0.0);
    if total_depth < 0.001 {
        println!("Facing: no depth to cut (start_z={}, end_z={}, total_depth={})", start_z, end_z, total_depth);
        return moves;
    }

    match mode {
        FacingMode::RoughClearing => {
            // Zigzag across the full stock XY, multiple Z passes from stock top to target
            let stepover = tool.diameter * params.stepover;

            // Extend by tool radius so edges are fully cleared
            let x_min = stock_min.x - tool_r;
            let x_max = stock_max.x + tool_r;
            let y_min = stock_min.y - tool_r;
            let y_max = stock_max.y + tool_r;

            let num_z_passes = (total_depth / depth_of_cut).ceil() as usize;

            for z_pass in 0..num_z_passes {
                let z = (start_z - (z_pass + 1) as f32 * depth_of_cut).max(end_z);

                let mut y = y_min;
                let mut row = 0usize;
                let mut first_cut_at_z = true;

                while y <= y_max + 0.001 {
                    let (line_start, line_end) = if row % 2 == 0 {
                        (vec3(x_min, y, z), vec3(x_max, y, z))
                    } else {
                        (vec3(x_max, y, z), vec3(x_min, y, z))
                    };

                    if first_cut_at_z {
                        let approach = vec3(line_start.x, line_start.y, safe_z);
                        if !moves.is_empty() {
                            let last_pos = moves.last().map(|m: &ToolpathMove| m.to).unwrap_or(approach);
                            moves.push(ToolpathMove { from: last_pos, to: vec3(last_pos.x, last_pos.y, safe_z), is_rapid: true, is_entry: false });
                        }
                        moves.push(ToolpathMove { from: moves.last().map(|m| m.to).unwrap_or(approach), to: approach, is_rapid: true, is_entry: false });

                        // Entry: for facing, start at stock edge so ramp along first row
                        let prev_z = if z_pass == 0 { start_z } else { (start_z - z_pass as f32 * depth_of_cut).max(end_z) };
                        let step_down = (prev_z - z).max(0.01);
                        match entry {
                            EntryStrategy::Plunge => {
                                moves.push(ToolpathMove { from: approach, to: vec3(line_start.x, line_start.y, z), is_rapid: false, is_entry: true });
                            }
                            EntryStrategy::Ramp | EntryStrategy::Helix => {
                                let ramp_run = step_down / ramp_angle.to_radians().tan();
                                let dir = (line_end - line_start).normalize();
                                let max_ramp = (line_end - line_start).magnitude() * 0.5;
                                let ramp_end_xy = line_start + dir * ramp_run.min(max_ramp);
                                let ramp_start = vec3(line_start.x, line_start.y, prev_z);
                                moves.push(ToolpathMove { from: approach, to: ramp_start, is_rapid: true, is_entry: false });
                                moves.push(ToolpathMove { from: ramp_start, to: vec3(ramp_end_xy.x, ramp_end_xy.y, z), is_rapid: false, is_entry: true });
                                moves.push(ToolpathMove { from: vec3(ramp_end_xy.x, ramp_end_xy.y, z), to: line_start, is_rapid: false, is_entry: false });
                            }
                        }
                        first_cut_at_z = false;
                    } else {
                        // Skim link to next row
                        let prev = moves.last().map(|m| m.to).unwrap_or(line_start);
                        if (prev - line_start).magnitude() > 0.01 {
                            moves.push(ToolpathMove { from: prev, to: line_start, is_rapid: false, is_entry: false });
                        }
                    }

                    moves.push(ToolpathMove { from: line_start, to: line_end, is_rapid: false, is_entry: false });

                    y += stepover;
                    row += 1;
                }
            }
        }

        FacingMode::SurfaceFinish => {
            // Surface finish: zigzag across the selected face boundary at face Z
            // Uses a finer stepover (25% of rough stepover) for surface quality
            let finish_stepover = tool.diameter * params.stepover * 0.5;

            // Determine the XY bounds from the face boundary loops, not stock
            let (face_x_min, face_x_max, face_y_min, face_y_max) = if !boundary_loops.is_empty() {
                let mut xmin = f32::INFINITY;
                let mut xmax = f32::NEG_INFINITY;
                let mut ymin = f32::INFINITY;
                let mut ymax = f32::NEG_INFINITY;
                for lp in boundary_loops {
                    for p in lp {
                        xmin = xmin.min(p.x);
                        xmax = xmax.max(p.x);
                        ymin = ymin.min(p.y);
                        ymax = ymax.max(p.y);
                    }
                }
                (xmin - tool_r, xmax + tool_r, ymin - tool_r, ymax + tool_r)
            } else {
                // Fallback to stock bounds
                (stock_min.x - tool_r, stock_max.x + tool_r,
                 stock_min.y - tool_r, stock_max.y + tool_r)
            };

            // Build 2D polylines from boundary loops for clipping
            let mut boundary_polys: Vec<Polyline> = Vec::new();
            for lp in boundary_loops {
                if lp.len() < 3 { continue; }
                let mut poly: Polyline = Polyline::new();
                for p in lp {
                    poly.add(p.x as f64, p.y as f64, 0.0);
                }
                poly.set_is_closed(true);
                boundary_polys.push(poly);
            }

            // Single pass at end_z (the face Z)
            let z = end_z;
            let mut y = face_y_min;
            let mut row = 0usize;
            let mut first_cut = true;

            while y <= face_y_max + 0.001 {
                let (raw_start_x, raw_end_x) = if row % 2 == 0 {
                    (face_x_min, face_x_max)
                } else {
                    (face_x_max, face_x_min)
                };

                // Clip row against boundary: find intersections with outermost boundary
                // For simplicity, use the bounding approach — the row spans the face bounds
                // which is close enough for most faces. For complex boundaries, we clip.
                let line_start;
                let line_end;

                if !boundary_polys.is_empty() {
                    // Clip the scanline against the outer boundary (first loop)
                    // Find X intersections of this Y row with the boundary
                    let mut x_intersections: Vec<f32> = Vec::new();
                    let poly = &boundary_polys[0];
                    let count = poly.vertex_count();
                    for i in 0..count {
                        let p1 = poly.at(i).pos();
                        let p2 = poly.at((i + 1) % count).pos();
                        let y1 = p1.y as f32;
                        let y2 = p2.y as f32;
                        if (y1 <= y && y2 > y) || (y2 <= y && y1 > y) {
                            let t = (y as f64 - p1.y) / (p2.y - p1.y);
                            let x_hit = p1.x + t * (p2.x - p1.x);
                            x_intersections.push(x_hit as f32);
                        }
                    }
                    x_intersections.sort_by(|a, b| a.partial_cmp(b).unwrap());

                    if x_intersections.len() >= 2 {
                        // Use outermost intersections, offset by tool radius
                        let clip_min = x_intersections[0] - tool_r;
                        let clip_max = x_intersections[x_intersections.len() - 1] + tool_r;
                        if row % 2 == 0 {
                            line_start = vec3(clip_min, y, z);
                            line_end = vec3(clip_max, y, z);
                        } else {
                            line_start = vec3(clip_max, y, z);
                            line_end = vec3(clip_min, y, z);
                        }
                    } else {
                        // No intersection at this Y, skip row
                        y += finish_stepover;
                        row += 1;
                        continue;
                    }
                } else {
                    line_start = vec3(raw_start_x, y, z);
                    line_end = vec3(if row % 2 == 0 { face_x_max } else { face_x_min }, y, z);
                }

                if first_cut {
                    let approach = vec3(line_start.x, line_start.y, safe_z);
                    moves.push(ToolpathMove { from: approach, to: approach, is_rapid: true, is_entry: false });
                    // Plunge to cut depth — single pass, light cut
                    moves.push(ToolpathMove { from: approach, to: line_start, is_rapid: false, is_entry: true });
                    first_cut = false;
                } else {
                    let prev = moves.last().map(|m| m.to).unwrap_or(line_start);
                    if (prev - line_start).magnitude() > 0.01 {
                        moves.push(ToolpathMove { from: prev, to: line_start, is_rapid: false, is_entry: false });
                    }
                }

                moves.push(ToolpathMove { from: line_start, to: line_end, is_rapid: false, is_entry: false });

                y += finish_stepover;
                row += 1;
            }
        }
    }

    // Final retract
    if let Some(last) = moves.last() {
        let last_pos = last.to;
        moves.push(ToolpathMove { from: last_pos, to: vec3(last_pos.x, last_pos.y, safe_z), is_rapid: true, is_entry: false });
    }

    println!("Facing ({:?}): generated {} moves, start_z={:.2}, end_z={:.2}", mode, moves.len(), start_z, end_z);
    moves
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

/// Build a 2D coordinate frame from a face normal.
/// Returns (u_axis, v_axis, origin) where u and v span the face plane.
fn face_frame(normal: Vec3, boundary_loops: &[Vec<Vec3>]) -> (Vec3, Vec3, Vec3) {
    let n = normal.normalize();

    // Pick a reference vector not parallel to the normal
    let ref_vec = if n.z.abs() > 0.9 { vec3(1.0, 0.0, 0.0) } else { vec3(0.0, 0.0, 1.0) };
    let u = n.cross(ref_vec).normalize();
    let v = n.cross(u).normalize();

    // Origin = centroid of all boundary points
    let mut sum = vec3(0.0, 0.0, 0.0);
    let mut count = 0u32;
    for lp in boundary_loops {
        for p in lp {
            sum += *p;
            count += 1;
        }
    }
    let origin = if count > 0 { sum / count as f32 } else { vec3(0.0, 0.0, 0.0) };
    (u, v, origin)
}

/// Project a 3D point onto a face plane, returning 2D coordinates.
fn project_to_face(p: Vec3, u: Vec3, v: Vec3, origin: Vec3) -> (f64, f64) {
    let d = p - origin;
    (d.dot(u) as f64, d.dot(v) as f64)
}

/// Unproject a 2D face-plane point back to 3D at a given depth along the cutting axis.
/// For a horizontal face (normal ~= Z), this puts points at the given z.
/// For other faces, it reconstructs the 3D position on the face plane.
fn unproject_from_face(px: f64, py: f64, u: Vec3, v: Vec3, origin: Vec3) -> Vec3 {
    origin + u * px as f32 + v * py as f32
}

fn generate_helix_entry(
    center: Vec3,
    from_z: f32,
    to_z: f32,
    tool: &Tool,
    ramp_angle_deg: f32,
) -> (Vec<ToolpathMove>, Vec3) {
    let mut moves = Vec::new();
    let descent = (from_z - to_z).abs();
    if descent < 0.001 {
        return (moves, vec3(center.x, center.y, to_z));
    }

    let helix_radius = tool.diameter * 0.375;
    let ramp_rad = ramp_angle_deg.to_radians();
    let circumference = 2.0 * std::f32::consts::PI * helix_radius;
    let z_per_rev = (circumference * ramp_rad.tan()).max(0.01);

    let total_revs = descent / z_per_rev;
    let steps_per_rev = 36_usize;
    let total_steps = ((total_revs * steps_per_rev as f32).ceil() as usize).max(1);
    let angle_step = 2.0 * std::f32::consts::PI / steps_per_rev as f32;
    let z_step = descent / total_steps as f32;

    let mut cursor = vec3(center.x + helix_radius, center.y, from_z);

    for step in 1..=total_steps {
        let angle = step as f32 * angle_step;
        let z = (from_z - step as f32 * z_step).max(to_z);
        let x = center.x + helix_radius * angle.cos();
        let y = center.y + helix_radius * angle.sin();
        let pt = vec3(x, y, z);
        moves.push(ToolpathMove { from: cursor, to: pt, is_rapid: false, is_entry: true });
        cursor = pt;
    }

    let final_pt = vec3(center.x + helix_radius, center.y, to_z);
    if (cursor - final_pt).magnitude() > 0.01 {
        moves.push(ToolpathMove { from: cursor, to: final_pt, is_rapid: false, is_entry: true });
        cursor = final_pt;
    }

    (moves, cursor)
}

fn generate_ramp_entry(
    start_pt: Vec3,
    ramp_toward: Vec3,
    from_z: f32,
    to_z: f32,
    ramp_angle_deg: f32,
) -> (Vec<ToolpathMove>, Vec3) {
    let mut moves = Vec::new();
    let descent = (from_z - to_z).abs();
    if descent < 0.001 {
        return (moves, vec3(start_pt.x, start_pt.y, to_z));
    }

    let ramp_rad = ramp_angle_deg.to_radians();
    let dir = vec3(ramp_toward.x - start_pt.x, ramp_toward.y - start_pt.y, 0.0);
    let seg_len = dir.magnitude();
    if seg_len < 0.01 {
        let pt = vec3(start_pt.x, start_pt.y, to_z);
        moves.push(ToolpathMove { from: vec3(start_pt.x, start_pt.y, from_z), to: pt, is_rapid: false, is_entry: true });
        return (moves, pt);
    }
    let dir_n = dir / seg_len;

    let ramp_length = seg_len.min(50.0);
    let z_per_pass = (ramp_length * ramp_rad.tan()).max(0.01);

    let end_xy = vec3(start_pt.x + dir_n.x * ramp_length, start_pt.y + dir_n.y * ramp_length, 0.0);
    let mut cursor = vec3(start_pt.x, start_pt.y, from_z);
    let mut current_z = from_z;

    while current_z > to_z + 0.001 {
        let next_z = (current_z - z_per_pass).max(to_z);
        let fwd = vec3(end_xy.x, end_xy.y, next_z);
        moves.push(ToolpathMove { from: cursor, to: fwd, is_rapid: false, is_entry: true });
        cursor = fwd;
        current_z = next_z;

        if current_z <= to_z + 0.001 { break; }

        let next_z2 = (current_z - z_per_pass).max(to_z);
        let ret = vec3(start_pt.x, start_pt.y, next_z2);
        moves.push(ToolpathMove { from: cursor, to: ret, is_rapid: false, is_entry: true });
        cursor = ret;
        current_z = next_z2;
    }

    (moves, cursor)
}

pub fn generate_pocket(
    boundary_loops: &Vec<Vec<Vec3>>,
    tool: &Tool,
    params: &CuttingParameters,
    start_z: f32,
    end_z: f32,
    filter_tolerance: f32,
    smoothing_tolerance: f32,
    face_normal: Option<Vec3>,
    mode: PocketMode,
    entry: EntryStrategy,
    ramp_angle: f32,
    radial_stock: f32,
    axial_stock: f32,
    finishing_pass: bool,
) -> Vec<ToolpathMove> {
    let mut moves = Vec::new();
    println!("--- Generate Pocket Start ---");
    println!("Mode: {:?}", mode);
    println!("Boundary Loops: {}", boundary_loops.len());
    println!("Params: StartZ={}, EndZ={}, DepthCut={}", start_z, end_z, params.depth_of_cut);
    println!("Tool: Dia={}", tool.diameter);

    let tool_radius = tool.diameter as f64 * 0.5;

    let normal = face_normal.unwrap_or(vec3(0.0, 0.0, 1.0));
    let (u_axis, v_axis, origin) = face_frame(normal, boundary_loops);

    let mut pattern_contours = Vec::new();
    for loop_pts in boundary_loops {
        println!("  Loop with {} points", loop_pts.len());
        let mut poly = Polyline::new();
        for p in loop_pts {
            let (px, py) = project_to_face(*p, u_axis, v_axis, origin);
            poly.add_vertex(PlineVertex::new(px, py, 0.0));
        }
        poly.set_is_closed(true);
        let area = poly.area();
        println!("    2D area: {:.2}", area);
        pattern_contours.push(poly);
    }

    if smoothing_tolerance > 0.001 {
         let mut smoothed_contours = Vec::new();
         for p in &pattern_contours {
             let eroded = p.parallel_offset(-smoothing_tolerance as f64);
             for e_poly in eroded {
                 let dilated = e_poly.parallel_offset(smoothing_tolerance as f64);
                 for d_poly in dilated {
                      let eroded2 = d_poly.parallel_offset(-smoothing_tolerance as f64);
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

    // Winding: ensure outermost loop is CCW, inner loops CW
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

    let resolved_contours_copy = resolved_contours.clone();
    let mut current_shape = Shape::from_plines(resolved_contours);
    let mut stepover_dist = tool.diameter as f64 * params.stepover as f64;
    if stepover_dist < 0.001 { stepover_dist = 0.001; }

    // Offset direction depends on mode; radial_stock adds extra wall material during roughing
    let stock_extra = radial_stock as f64;
    let initial_offset = match mode {
        PocketMode::ClearInside => -(tool_radius + stock_extra),
        PocketMode::ClearOutside => tool_radius + stock_extra,
        PocketMode::ContourOnly => -(tool_radius + stock_extra),
    };
    let step_offset = match mode {
        PocketMode::ClearInside => -stepover_dist,
        PocketMode::ClearOutside => stepover_dist,
        PocketMode::ContourOnly => 0.0, // no further passes
    };

    println!("Initial offset: {:.3}, step offset: {:.3}", initial_offset, step_offset);
    current_shape = current_shape.parallel_offset(initial_offset, ShapeOffsetOptions::default());

    if current_shape.ccw_plines.is_empty() && current_shape.cw_plines.is_empty() {
        println!("Shape empty after tool radius offset. Tool might be too big for pocket.");
    }

    let mut pocket_passes: Vec<Vec<Polyline>> = Vec::new();
    let mut iterations = 0;

    // For ClearOutside, limit expansion to a reasonable bound (stock size or 10x tool dia)
    let max_outside_passes = if mode == PocketMode::ClearOutside { 50 } else { 100 };

    loop {
        if (current_shape.ccw_plines.is_empty() && current_shape.cw_plines.is_empty()) || iterations >= max_outside_passes {
            break;
        }

        let mut next_pass = Vec::new();
        for ip in &current_shape.ccw_plines { next_pass.push(ip.polyline.clone()); }
        for ip in &current_shape.cw_plines { next_pass.push(ip.polyline.clone()); }

        if next_pass.is_empty() { break; }

        println!("Pass {}: {} contours", iterations, next_pass.len());

        // Shortest path linking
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

        if mode == PocketMode::ContourOnly { break; }

        current_shape = current_shape.parallel_offset(step_offset, ShapeOffsetOptions::default());
        iterations += 1;
    }

    println!("Total Pocket Passes: {}", pocket_passes.len());

    // Roughing stops short by axial_stock; finishing goes to full end_z
    let rough_end_z = if finishing_pass { end_z + axial_stock } else { end_z };
    let total_depth = (start_z - rough_end_z).abs();
    let depth_cut = params.depth_of_cut.abs();
    if total_depth < 0.001 && !finishing_pass {
        println!("Total depth is near zero: {}. Returning empty.", total_depth);
        return moves;
    }

    let safe_rapid_z = start_z + 5.0;
    let mut cursor = vec3(0.0, 0.0, safe_rapid_z);
    let skim_clearance = 0.5_f32;
    let mut prev_z = start_z;

    // --- Roughing passes ---
    if total_depth > 0.001 {
        let num_passes = (total_depth / depth_cut).ceil() as i32;
        println!("Generating {} roughing z-passes (rough_end_z={:.3})", num_passes, rough_end_z);

        for i in 1..=num_passes {
            let z = (start_z - (i as f32 * depth_cut).min(total_depth)).max(rough_end_z);
            let skim_z = z + skim_clearance;
            let mut first_contour_in_level = true;

            for pass_layer in &pocket_passes {
                for poly in pass_layer {
                    let count = poly.vertex_count();
                    if count < 2 { continue; }

                    let mut poly_pts = Vec::new();
                    for j in 0..count {
                         let v = poly.at(j).pos();
                         let p3d = unproject_from_face(v.x, v.y, u_axis, v_axis, origin);
                         poly_pts.push(vec3(p3d.x, p3d.y, z));
                    }
                    if poly.is_closed() {
                         let v0 = poly.at(0).pos();
                         let p3d = unproject_from_face(v0.x, v0.y, u_axis, v_axis, origin);
                         poly_pts.push(vec3(p3d.x, p3d.y, z));
                    }
                    if poly_pts.is_empty() { continue; }

                    let start_pt = poly_pts[0];

                    if first_contour_in_level {
                        match entry {
                            EntryStrategy::Plunge => {
                                let rapid_pt = vec3(start_pt.x, start_pt.y, safe_rapid_z);
                                if (cursor - rapid_pt).magnitude() > 0.001 {
                                    moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                                    cursor = rapid_pt;
                                }
                                let plunge_pt = vec3(start_pt.x, start_pt.y, z);
                                moves.push(ToolpathMove { from: cursor, to: plunge_pt, is_rapid: false, is_entry: true });
                                cursor = plunge_pt;
                            }
                            EntryStrategy::Helix => {
                                let helix_radius = tool.diameter * 0.375;
                                let approach_pt = vec3(start_pt.x + helix_radius, start_pt.y, safe_rapid_z);
                                if (cursor - approach_pt).magnitude() > 0.001 {
                                    moves.push(ToolpathMove { from: cursor, to: approach_pt, is_rapid: true, is_entry: false });
                                    cursor = approach_pt;
                                }
                                let helix_top = vec3(start_pt.x + helix_radius, start_pt.y, prev_z);
                                moves.push(ToolpathMove { from: cursor, to: helix_top, is_rapid: true, is_entry: false });
                                cursor = helix_top;

                                let (helix_moves, helix_end) = generate_helix_entry(
                                    start_pt, prev_z, z, tool, ramp_angle,
                                );
                                for m in &helix_moves {
                                    moves.push(*m);
                                }
                                cursor = helix_end;

                                if (cursor - start_pt).magnitude() > 0.01 {
                                    moves.push(ToolpathMove { from: cursor, to: start_pt, is_rapid: false, is_entry: false });
                                    cursor = start_pt;
                                }
                            }
                            EntryStrategy::Ramp => {
                                let rapid_pt = vec3(start_pt.x, start_pt.y, safe_rapid_z);
                                if (cursor - rapid_pt).magnitude() > 0.001 {
                                    moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                                    cursor = rapid_pt;
                                }
                                let ramp_top = vec3(start_pt.x, start_pt.y, prev_z);
                                moves.push(ToolpathMove { from: cursor, to: ramp_top, is_rapid: true, is_entry: false });
                                cursor = ramp_top;

                                let ramp_toward = if poly_pts.len() > 1 { poly_pts[1] } else { start_pt };
                                let (ramp_moves, ramp_end) = generate_ramp_entry(
                                    start_pt, ramp_toward, prev_z, z, ramp_angle,
                                );
                                for m in &ramp_moves {
                                    moves.push(*m);
                                }
                                cursor = ramp_end;

                                if (cursor - start_pt).magnitude() > 0.01 {
                                    moves.push(ToolpathMove { from: cursor, to: start_pt, is_rapid: false, is_entry: false });
                                    cursor = start_pt;
                                }
                            }
                        }
                        first_contour_in_level = false;
                    } else {
                        let lift_pt = vec3(cursor.x, cursor.y, skim_z);
                        moves.push(ToolpathMove { from: cursor, to: lift_pt, is_rapid: false, is_entry: false });
                        let traverse_pt = vec3(start_pt.x, start_pt.y, skim_z);
                        moves.push(ToolpathMove { from: lift_pt, to: traverse_pt, is_rapid: false, is_entry: false });
                        let drop_pt = vec3(start_pt.x, start_pt.y, z);
                        moves.push(ToolpathMove { from: traverse_pt, to: drop_pt, is_rapid: false, is_entry: false });
                        cursor = drop_pt;
                    }

                    for next_pt in poly_pts.iter().skip(1) {
                        moves.push(ToolpathMove { from: cursor, to: *next_pt, is_rapid: false, is_entry: false });
                        cursor = *next_pt;
                    }
                }
            }

            let retract_pt = vec3(cursor.x, cursor.y, safe_rapid_z);
            moves.push(ToolpathMove { from: cursor, to: retract_pt, is_rapid: true, is_entry: false });
            cursor = retract_pt;
            prev_z = z;
        }
    }

    // --- Finishing pass: wall contour + floor cleanup at full depth ---
    if finishing_pass && (radial_stock > 0.001 || axial_stock > 0.001) {
        println!("--- Finishing Pass ---");
        let finish_z = end_z;

        // Wall finishing: single contour at tool_radius offset (no stock) at each Z
        let finish_wall_offset = match mode {
            PocketMode::ClearInside => -tool_radius,
            PocketMode::ClearOutside => tool_radius,
            PocketMode::ContourOnly => -tool_radius,
        };
        let finish_shape = Shape::from_plines(resolved_contours_copy.clone())
            .parallel_offset(finish_wall_offset, ShapeOffsetOptions::default());

        let mut finish_contours = Vec::new();
        for ip in &finish_shape.ccw_plines { finish_contours.push(ip.polyline.clone()); }
        for ip in &finish_shape.cw_plines { finish_contours.push(ip.polyline.clone()); }

        if !finish_contours.is_empty() {
            // Wall passes: step down from rough_end_z to finish_z, then trace contour at each level
            let wall_depth = (rough_end_z - finish_z).abs();
            let wall_passes = if wall_depth > 0.001 {
                (wall_depth / depth_cut).ceil() as i32
            } else {
                1
            };

            for wi in 0..wall_passes {
                let wz = if wall_passes == 1 && wall_depth < 0.001 {
                    finish_z
                } else {
                    (rough_end_z - ((wi + 1) as f32 * depth_cut).min(wall_depth)).max(finish_z)
                };

                for poly in &finish_contours {
                    let count = poly.vertex_count();
                    if count < 2 { continue; }

                    let mut poly_pts = Vec::new();
                    for j in 0..count {
                        let v = poly.at(j).pos();
                        let p3d = unproject_from_face(v.x, v.y, u_axis, v_axis, origin);
                        poly_pts.push(vec3(p3d.x, p3d.y, wz));
                    }
                    if poly.is_closed() {
                        let v0 = poly.at(0).pos();
                        let p3d = unproject_from_face(v0.x, v0.y, u_axis, v_axis, origin);
                        poly_pts.push(vec3(p3d.x, p3d.y, wz));
                    }
                    if poly_pts.is_empty() { continue; }

                    let start_pt = poly_pts[0];
                    let rapid_pt = vec3(start_pt.x, start_pt.y, safe_rapid_z);
                    if (cursor - rapid_pt).magnitude() > 0.001 {
                        moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                        cursor = rapid_pt;
                    }
                    let plunge_pt = vec3(start_pt.x, start_pt.y, wz);
                    moves.push(ToolpathMove { from: cursor, to: plunge_pt, is_rapid: false, is_entry: false });
                    cursor = plunge_pt;

                    for next_pt in poly_pts.iter().skip(1) {
                        moves.push(ToolpathMove { from: cursor, to: *next_pt, is_rapid: false, is_entry: false });
                        cursor = *next_pt;
                    }

                    let retract_pt = vec3(cursor.x, cursor.y, safe_rapid_z);
                    moves.push(ToolpathMove { from: cursor, to: retract_pt, is_rapid: true, is_entry: false });
                    cursor = retract_pt;
                }
            }

            // Floor finishing: run all pocket passes once at finish_z
            if axial_stock > 0.001 {
                println!("Floor finishing at z={:.3}", finish_z);
                let mut first_floor = true;
                let skim_z = finish_z + skim_clearance;

                for pass_layer in &pocket_passes {
                    for poly in pass_layer {
                        let count = poly.vertex_count();
                        if count < 2 { continue; }

                        let mut poly_pts = Vec::new();
                        for j in 0..count {
                            let v = poly.at(j).pos();
                            let p3d = unproject_from_face(v.x, v.y, u_axis, v_axis, origin);
                            poly_pts.push(vec3(p3d.x, p3d.y, finish_z));
                        }
                        if poly.is_closed() {
                            let v0 = poly.at(0).pos();
                            let p3d = unproject_from_face(v0.x, v0.y, u_axis, v_axis, origin);
                            poly_pts.push(vec3(p3d.x, p3d.y, finish_z));
                        }
                        if poly_pts.is_empty() { continue; }

                        let start_pt = poly_pts[0];
                        if first_floor {
                            let rapid_pt = vec3(start_pt.x, start_pt.y, safe_rapid_z);
                            if (cursor - rapid_pt).magnitude() > 0.001 {
                                moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                                cursor = rapid_pt;
                            }
                            let plunge_pt = vec3(start_pt.x, start_pt.y, finish_z);
                            moves.push(ToolpathMove { from: cursor, to: plunge_pt, is_rapid: false, is_entry: false });
                            cursor = plunge_pt;
                            first_floor = false;
                        } else {
                            let lift_pt = vec3(cursor.x, cursor.y, skim_z);
                            moves.push(ToolpathMove { from: cursor, to: lift_pt, is_rapid: false, is_entry: false });
                            let traverse_pt = vec3(start_pt.x, start_pt.y, skim_z);
                            moves.push(ToolpathMove { from: lift_pt, to: traverse_pt, is_rapid: false, is_entry: false });
                            let drop_pt = vec3(start_pt.x, start_pt.y, finish_z);
                            moves.push(ToolpathMove { from: traverse_pt, to: drop_pt, is_rapid: false, is_entry: false });
                            cursor = drop_pt;
                        }

                        for next_pt in poly_pts.iter().skip(1) {
                            moves.push(ToolpathMove { from: cursor, to: *next_pt, is_rapid: false, is_entry: false });
                            cursor = *next_pt;
                        }
                    }
                }

                let retract_pt = vec3(cursor.x, cursor.y, safe_rapid_z);
                moves.push(ToolpathMove { from: cursor, to: retract_pt, is_rapid: true, is_entry: false });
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
    face_normal: Option<Vec3>,
    entry: EntryStrategy,
    ramp_angle: f32,
    radial_stock: f32,
    finishing_pass: bool,
) -> Vec<ToolpathMove> {
    let mut moves = Vec::new();

    let normal = face_normal.unwrap_or(vec3(0.0, 0.0, 1.0));
    let (u_axis, v_axis, origin) = face_frame(normal, loops);

    let mut pattern_contours = Vec::new();
    for loop_pts in loops {
         if loop_pts.len() < 3 { continue; }
         let mut poly = Polyline::new();
         for p in loop_pts {
             let (px, py) = project_to_face(*p, u_axis, v_axis, origin);
             poly.add_vertex(PlineVertex::new(px, py, 0.0));
         }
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
    
    let stock_extra = radial_stock as f64;
    let rough_offset_val = match side {
        ContourSide::Inside => -(tool.diameter as f64 * 0.5 + stock_extra),
        ContourSide::Outside => tool.diameter as f64 * 0.5 + stock_extra,
    };
    let finish_offset_val = match side {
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

    let shape = Shape::from_plines(pattern_contours.clone());
    let offset_shape = shape.parallel_offset(rough_offset_val, ShapeOffsetOptions::default());

    let mut final_contours = Vec::new();
    for ip in offset_shape.ccw_plines { final_contours.push(ip.polyline); }
    for ip in offset_shape.cw_plines { final_contours.push(ip.polyline); }

    let mut smoothed_loops = Vec::new();
    for l in final_contours {
        let count = l.vertex_count();
        if count < 2 { continue; }
        let mut loop_pts = Vec::new();
        for j in 0..count {
            let v = l.at(j);
            let p3d = unproject_from_face(v.x, v.y, u_axis, v_axis, origin);
            loop_pts.push(p3d);
        }
        smoothed_loops.push(smooth_path(&loop_pts, 2, true));
    }

    // Pre-compute finishing contours if needed
    let mut finish_loops = Vec::new();
    if finishing_pass && radial_stock > 0.001 {
        let finish_shape_src = Shape::from_plines(pattern_contours);
        let finish_offset_shape = finish_shape_src.parallel_offset(finish_offset_val, ShapeOffsetOptions::default());
        let mut finish_contours = Vec::new();
        for ip in finish_offset_shape.ccw_plines { finish_contours.push(ip.polyline); }
        for ip in finish_offset_shape.cw_plines { finish_contours.push(ip.polyline); }
        for l in finish_contours {
            let count = l.vertex_count();
            if count < 2 { continue; }
            let mut loop_pts = Vec::new();
            for j in 0..count {
                let v = l.at(j);
                let p3d = unproject_from_face(v.x, v.y, u_axis, v_axis, origin);
                loop_pts.push(p3d);
            }
            finish_loops.push(smooth_path(&loop_pts, 2, true));
        }
    }

    let total_depth = (start_z - end_z).abs();
    let depth_cut = params.depth_of_cut.abs();
    let num_passes = (total_depth / depth_cut).ceil() as i32;
    let safe_rapid_z = start_z + 5.0;
    let mut cursor = vec3(0.0, 0.0, safe_rapid_z);

    for loop_pts in &smoothed_loops {
        if loop_pts.len() < 3 { continue; }

        let first = loop_pts[0];
        let second = if loop_pts.len() > 1 { loop_pts[1] } else { first };
        let mut prev_z = start_z;

        for i in 1..=num_passes {
            let mut z = start_z - (i as f32) * depth_cut;
            if z < end_z { z = end_z; }

            match entry {
                EntryStrategy::Plunge => {
                    let rapid_pt = vec3(first.x, first.y, safe_rapid_z);
                    if (cursor - rapid_pt).magnitude() > 0.001 {
                        moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                        cursor = rapid_pt;
                    }
                    let plunge_pt = vec3(first.x, first.y, z);
                    moves.push(ToolpathMove { from: cursor, to: plunge_pt, is_rapid: false, is_entry: true });
                    cursor = plunge_pt;
                }
                EntryStrategy::Ramp => {
                    let rapid_pt = vec3(first.x, first.y, safe_rapid_z);
                    if (cursor - rapid_pt).magnitude() > 0.001 {
                        moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                        cursor = rapid_pt;
                    }
                    let ramp_top = vec3(first.x, first.y, prev_z);
                    moves.push(ToolpathMove { from: cursor, to: ramp_top, is_rapid: true, is_entry: false });
                    cursor = ramp_top;

                    let (ramp_moves, ramp_end) = generate_ramp_entry(
                        first, second, prev_z, z, ramp_angle,
                    );
                    for m in &ramp_moves { moves.push(*m); }
                    cursor = ramp_end;

                    let start_cut = vec3(first.x, first.y, z);
                    if (cursor - start_cut).magnitude() > 0.01 {
                        moves.push(ToolpathMove { from: cursor, to: start_cut, is_rapid: false, is_entry: false });
                        cursor = start_cut;
                    }
                }
                EntryStrategy::Helix => {
                    let helix_radius = tool.diameter * 0.375;
                    let approach_pt = vec3(first.x + helix_radius, first.y, safe_rapid_z);
                    if (cursor - approach_pt).magnitude() > 0.001 {
                        moves.push(ToolpathMove { from: cursor, to: approach_pt, is_rapid: true, is_entry: false });
                        cursor = approach_pt;
                    }
                    let helix_top = vec3(first.x + helix_radius, first.y, prev_z);
                    moves.push(ToolpathMove { from: cursor, to: helix_top, is_rapid: true, is_entry: false });
                    cursor = helix_top;

                    let (helix_moves, helix_end) = generate_helix_entry(
                        first, prev_z, z, tool, ramp_angle,
                    );
                    for m in &helix_moves { moves.push(*m); }
                    cursor = helix_end;

                    let start_cut = vec3(first.x, first.y, z);
                    if (cursor - start_cut).magnitude() > 0.01 {
                        moves.push(ToolpathMove { from: cursor, to: start_cut, is_rapid: false, is_entry: false });
                        cursor = start_cut;
                    }
                }
            }

            for v in loop_pts {
                moves.push(ToolpathMove { from: cursor, to: vec3(v.x, v.y, z), is_rapid: false, is_entry: false });
                cursor = vec3(v.x, v.y, z);
            }
            moves.push(ToolpathMove { from: cursor, to: vec3(first.x, first.y, z), is_rapid: false, is_entry: false });
            cursor = vec3(first.x, first.y, z);
            prev_z = z;
        }

        let retract_pt = vec3(first.x, first.y, safe_rapid_z);
        moves.push(ToolpathMove { from: cursor, to: retract_pt, is_rapid: true, is_entry: false });
        cursor = retract_pt;
    }

    // --- Finishing pass for contour: single pass at full depth with no stock ---
    if finishing_pass && radial_stock > 0.001 && !finish_loops.is_empty() {
        println!("--- Contour Finishing Pass ---");
        let total_depth_finish = (start_z - end_z).abs();
        let num_finish = (total_depth_finish / depth_cut).ceil() as i32;

        for finish_pts in &finish_loops {
            if finish_pts.len() < 3 { continue; }
            let first = finish_pts[0];
            let second = if finish_pts.len() > 1 { finish_pts[1] } else { first };

            for fi in 1..=num_finish {
                let mut fz = start_z - (fi as f32) * depth_cut;
                if fz < end_z { fz = end_z; }

                let rapid_pt = vec3(first.x, first.y, safe_rapid_z);
                if (cursor - rapid_pt).magnitude() > 0.001 {
                    moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                    cursor = rapid_pt;
                }
                let plunge_pt = vec3(first.x, first.y, fz);
                moves.push(ToolpathMove { from: cursor, to: plunge_pt, is_rapid: false, is_entry: false });
                cursor = plunge_pt;

                for v in finish_pts {
                    moves.push(ToolpathMove { from: cursor, to: vec3(v.x, v.y, fz), is_rapid: false, is_entry: false });
                    cursor = vec3(v.x, v.y, fz);
                }
                moves.push(ToolpathMove { from: cursor, to: vec3(first.x, first.y, fz), is_rapid: false, is_entry: false });
                cursor = vec3(first.x, first.y, fz);
            }

            let retract_pt = vec3(first.x, first.y, safe_rapid_z);
            moves.push(ToolpathMove { from: cursor, to: retract_pt, is_rapid: true, is_entry: false });
            cursor = retract_pt;
        }
    }

    moves
}

/// Adaptive clearing: trochoidal-style peeling with controlled engagement.
/// Unlike pocketing (full-width offset rings), adaptive uses a small radial stepover
/// with full depth passes, keeping tool engagement angle low and constant.
pub fn generate_adaptive(
    boundary_loops: &Vec<Vec<Vec3>>,
    tool: &Tool,
    params: &CuttingParameters,
    start_z: f32,
    end_z: f32,
    _filter_tolerance: f32,
    smoothing_tolerance: f32,
    face_normal: Option<Vec3>,
    mode: PocketMode,
    entry: EntryStrategy,
    ramp_angle: f32,
    radial_stock: f32,
    axial_stock: f32,
    finishing_pass: bool,
) -> Vec<ToolpathMove> {
    let mut moves = Vec::new();
    println!("--- Generate Adaptive Clearing ---");
    println!("Mode: {:?}, Boundary Loops: {}", mode, boundary_loops.len());

    let tool_radius = tool.diameter as f64 * 0.5;

    let normal = face_normal.unwrap_or(vec3(0.0, 0.0, 1.0));
    let (u_axis, v_axis, origin) = face_frame(normal, boundary_loops);

    // Convert boundary loops to 2D polylines
    let mut pattern_contours = Vec::new();
    for loop_pts in boundary_loops {
        let mut poly = Polyline::new();
        for p in loop_pts {
            let (px, py) = project_to_face(*p, u_axis, v_axis, origin);
            poly.add_vertex(PlineVertex::new(px, py, 0.0));
        }
        poly.set_is_closed(true);
        pattern_contours.push(poly);
    }

    if smoothing_tolerance > 0.001 {
        let mut smoothed = Vec::new();
        for p in &pattern_contours {
            let eroded = p.parallel_offset(-smoothing_tolerance as f64);
            for e_poly in eroded {
                let dilated = e_poly.parallel_offset(smoothing_tolerance as f64);
                for d_poly in dilated {
                    let eroded2 = d_poly.parallel_offset(-smoothing_tolerance as f64);
                    smoothed.extend(eroded2);
                }
            }
        }
        if !smoothed.is_empty() { pattern_contours = smoothed; }
    }

    if pattern_contours.is_empty() {
        println!("No contours after conversion.");
        return moves;
    }

    // Resolve winding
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

    let resolved_copy = resolved_contours.clone();

    // Adaptive stepover: smaller than pocketing for controlled engagement
    // Typically 8-15% of tool diameter for adaptive
    let adaptive_stepover = tool.diameter as f64 * params.stepover as f64 * 0.4;
    let adaptive_stepover = adaptive_stepover.max(0.1);

    let stock_extra = radial_stock as f64;
    let initial_offset = match mode {
        PocketMode::ClearInside => -(tool_radius + stock_extra),
        PocketMode::ClearOutside => tool_radius + stock_extra,
        PocketMode::ContourOnly => -(tool_radius + stock_extra),
    };
    let step_offset = match mode {
        PocketMode::ClearInside => -adaptive_stepover,
        PocketMode::ClearOutside => adaptive_stepover,
        PocketMode::ContourOnly => 0.0,
    };

    println!("Adaptive stepover: {:.3}mm (tool dia {:.1}, param stepover {:.2})",
             adaptive_stepover, tool.diameter, params.stepover);

    // Generate offset passes with small stepover
    let mut current_shape = Shape::from_plines(resolved_contours);
    current_shape = current_shape.parallel_offset(initial_offset, ShapeOffsetOptions::default());

    let mut adaptive_passes: Vec<Vec<Polyline>> = Vec::new();
    let max_passes = if mode == PocketMode::ClearOutside { 100 } else { 500 };
    let mut iterations = 0;

    loop {
        if (current_shape.ccw_plines.is_empty() && current_shape.cw_plines.is_empty()) || iterations >= max_passes {
            break;
        }

        let mut pass = Vec::new();
        for ip in &current_shape.ccw_plines { pass.push(ip.polyline.clone()); }
        for ip in &current_shape.cw_plines { pass.push(ip.polyline.clone()); }
        if pass.is_empty() { break; }

        // Nearest-neighbor linking
        let mut remaining = pass;
        let mut ordered = Vec::new();
        let mut head = if let Some(last_pass) = adaptive_passes.last() {
            if let Some(last_poly) = last_pass.last() {
                let vc = last_poly.vertex_count();
                if vc > 0 { last_poly.at(vc - 1).pos() } else { cavalier_contours::core::math::Vector2::new(0.0, 0.0) }
            } else { cavalier_contours::core::math::Vector2::new(0.0, 0.0) }
        } else { cavalier_contours::core::math::Vector2::new(0.0, 0.0) };

        while !remaining.is_empty() {
            let mut best_idx = 0;
            let mut min_d2 = f64::INFINITY;
            for (i, p) in remaining.iter().enumerate() {
                if p.vertex_count() == 0 { continue; }
                let start = p.at(0).pos();
                let d2 = (start.x - head.x).powi(2) + (start.y - head.y).powi(2);
                if d2 < min_d2 { min_d2 = d2; best_idx = i; }
            }
            if best_idx < remaining.len() {
                let p = remaining.remove(best_idx);
                let vc = p.vertex_count();
                if vc > 0 { head = p.at(vc - 1).pos(); }
                ordered.push(p);
            } else { break; }
        }

        adaptive_passes.push(ordered);
        if mode == PocketMode::ContourOnly { break; }

        current_shape = current_shape.parallel_offset(step_offset, ShapeOffsetOptions::default());
        iterations += 1;
    }

    println!("Adaptive: {} offset passes generated", adaptive_passes.len());

    // Key difference from pocketing: take full depth in fewer Z passes
    // Adaptive can handle deeper cuts because engagement is controlled
    let rough_end_z = if finishing_pass { end_z + axial_stock } else { end_z };
    let total_depth = (start_z - rough_end_z).abs();

    // Adaptive uses larger depth per pass — up to 2x the DOC setting
    // since radial engagement is controlled
    let adaptive_doc = params.depth_of_cut * 2.0;
    let depth_per_pass = adaptive_doc.max(0.1);

    if total_depth < 0.001 && !finishing_pass {
        println!("Adaptive: no depth to cut.");
        return moves;
    }

    let safe_z = start_z + 5.0;
    let mut cursor = vec3(0.0, 0.0, safe_z);
    let skim_clearance = 0.5_f32;
    let mut prev_z = start_z;

    // Z passes
    if total_depth > 0.001 {
        let num_z_passes = (total_depth / depth_per_pass).ceil() as i32;
        println!("Adaptive: {} Z passes (doc={:.2}mm, total depth={:.2}mm)", num_z_passes, depth_per_pass, total_depth);

        for zi in 1..=num_z_passes {
            let z = (start_z - (zi as f32 * depth_per_pass).min(total_depth)).max(rough_end_z);
            let skim_z = z + skim_clearance;
            let mut first_at_level = true;

            // Trace all adaptive passes at this Z level
            // Unlike pocketing which traces inside-out rings, adaptive traces
            // a continuous spiral path with small steps
            for pass_layer in &adaptive_passes {
                for poly in pass_layer {
                    let count = poly.vertex_count();
                    if count < 2 { continue; }

                    let mut pts: Vec<Vec3> = Vec::new();
                    for j in 0..count {
                        let v = poly.at(j).pos();
                        let p3d = unproject_from_face(v.x, v.y, u_axis, v_axis, origin);
                        pts.push(vec3(p3d.x, p3d.y, z));
                    }
                    if poly.is_closed() {
                        let v0 = poly.at(0).pos();
                        let p3d = unproject_from_face(v0.x, v0.y, u_axis, v_axis, origin);
                        pts.push(vec3(p3d.x, p3d.y, z));
                    }
                    if pts.is_empty() { continue; }

                    let start_pt = pts[0];

                    if first_at_level {
                        // Entry at this Z level
                        match entry {
                            EntryStrategy::Plunge => {
                                let rapid_pt = vec3(start_pt.x, start_pt.y, safe_z);
                                if (cursor - rapid_pt).magnitude() > 0.001 {
                                    moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                                    cursor = rapid_pt;
                                }
                                let plunge_pt = vec3(start_pt.x, start_pt.y, z);
                                moves.push(ToolpathMove { from: cursor, to: plunge_pt, is_rapid: false, is_entry: true });
                                cursor = plunge_pt;
                            }
                            EntryStrategy::Helix => {
                                let helix_r = tool.diameter * 0.375;
                                let approach = vec3(start_pt.x + helix_r, start_pt.y, safe_z);
                                if (cursor - approach).magnitude() > 0.001 {
                                    moves.push(ToolpathMove { from: cursor, to: approach, is_rapid: true, is_entry: false });
                                    cursor = approach;
                                }
                                let helix_top = vec3(start_pt.x + helix_r, start_pt.y, prev_z);
                                moves.push(ToolpathMove { from: cursor, to: helix_top, is_rapid: true, is_entry: false });
                                cursor = helix_top;

                                let (h_moves, h_end) = generate_helix_entry(start_pt, prev_z, z, tool, ramp_angle);
                                for m in &h_moves { moves.push(*m); }
                                cursor = h_end;

                                if (cursor - start_pt).magnitude() > 0.01 {
                                    moves.push(ToolpathMove { from: cursor, to: start_pt, is_rapid: false, is_entry: false });
                                    cursor = start_pt;
                                }
                            }
                            EntryStrategy::Ramp => {
                                let rapid_pt = vec3(start_pt.x, start_pt.y, safe_z);
                                if (cursor - rapid_pt).magnitude() > 0.001 {
                                    moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                                    cursor = rapid_pt;
                                }
                                let ramp_top = vec3(start_pt.x, start_pt.y, prev_z);
                                moves.push(ToolpathMove { from: cursor, to: ramp_top, is_rapid: true, is_entry: false });
                                cursor = ramp_top;

                                let toward = if pts.len() > 1 { pts[1] } else { start_pt };
                                let (r_moves, r_end) = generate_ramp_entry(start_pt, toward, prev_z, z, ramp_angle);
                                for m in &r_moves { moves.push(*m); }
                                cursor = r_end;

                                if (cursor - start_pt).magnitude() > 0.01 {
                                    moves.push(ToolpathMove { from: cursor, to: start_pt, is_rapid: false, is_entry: false });
                                    cursor = start_pt;
                                }
                            }
                        }
                        first_at_level = false;
                    } else {
                        // Skim link between contours at same Z
                        let lift = vec3(cursor.x, cursor.y, skim_z);
                        moves.push(ToolpathMove { from: cursor, to: lift, is_rapid: false, is_entry: false });
                        let traverse = vec3(start_pt.x, start_pt.y, skim_z);
                        moves.push(ToolpathMove { from: lift, to: traverse, is_rapid: false, is_entry: false });
                        let drop = vec3(start_pt.x, start_pt.y, z);
                        moves.push(ToolpathMove { from: traverse, to: drop, is_rapid: false, is_entry: false });
                        cursor = drop;
                    }

                    // Cut along the contour
                    for pt in pts.iter().skip(1) {
                        moves.push(ToolpathMove { from: cursor, to: *pt, is_rapid: false, is_entry: false });
                        cursor = *pt;
                    }
                }
            }

            // Retract between Z levels
            let retract = vec3(cursor.x, cursor.y, safe_z);
            moves.push(ToolpathMove { from: cursor, to: retract, is_rapid: true, is_entry: false });
            cursor = retract;
            prev_z = z;
        }
    }

    // Finishing pass
    if finishing_pass && (radial_stock > 0.001 || axial_stock > 0.001) {
        println!("--- Adaptive Finishing Pass ---");
        let finish_z = end_z;

        let finish_offset = match mode {
            PocketMode::ClearInside => -tool_radius,
            PocketMode::ClearOutside => tool_radius,
            PocketMode::ContourOnly => -tool_radius,
        };
        let finish_shape = Shape::from_plines(resolved_copy.clone())
            .parallel_offset(finish_offset, ShapeOffsetOptions::default());

        let mut finish_contours = Vec::new();
        for ip in &finish_shape.ccw_plines { finish_contours.push(ip.polyline.clone()); }
        for ip in &finish_shape.cw_plines { finish_contours.push(ip.polyline.clone()); }

        if !finish_contours.is_empty() {
            // Wall finish contour at final depth
            for poly in &finish_contours {
                let count = poly.vertex_count();
                if count < 2 { continue; }

                let mut pts = Vec::new();
                for j in 0..count {
                    let v = poly.at(j).pos();
                    let p3d = unproject_from_face(v.x, v.y, u_axis, v_axis, origin);
                    pts.push(vec3(p3d.x, p3d.y, finish_z));
                }
                if poly.is_closed() {
                    let v0 = poly.at(0).pos();
                    let p3d = unproject_from_face(v0.x, v0.y, u_axis, v_axis, origin);
                    pts.push(vec3(p3d.x, p3d.y, finish_z));
                }
                if pts.is_empty() { continue; }

                let start_pt = pts[0];
                let rapid_pt = vec3(start_pt.x, start_pt.y, safe_z);
                if (cursor - rapid_pt).magnitude() > 0.001 {
                    moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                    cursor = rapid_pt;
                }
                let plunge = vec3(start_pt.x, start_pt.y, finish_z);
                moves.push(ToolpathMove { from: cursor, to: plunge, is_rapid: false, is_entry: false });
                cursor = plunge;

                for pt in pts.iter().skip(1) {
                    moves.push(ToolpathMove { from: cursor, to: *pt, is_rapid: false, is_entry: false });
                    cursor = *pt;
                }

                let retract = vec3(cursor.x, cursor.y, safe_z);
                moves.push(ToolpathMove { from: cursor, to: retract, is_rapid: true, is_entry: false });
                cursor = retract;
            }

            // Floor cleanup at full depth
            if axial_stock > 0.001 {
                println!("Adaptive floor finish at z={:.3}", finish_z);
                let skim_z = finish_z + skim_clearance;
                let mut first_floor = true;

                for pass_layer in &adaptive_passes {
                    for poly in pass_layer {
                        let count = poly.vertex_count();
                        if count < 2 { continue; }

                        let mut pts = Vec::new();
                        for j in 0..count {
                            let v = poly.at(j).pos();
                            let p3d = unproject_from_face(v.x, v.y, u_axis, v_axis, origin);
                            pts.push(vec3(p3d.x, p3d.y, finish_z));
                        }
                        if poly.is_closed() {
                            let v0 = poly.at(0).pos();
                            let p3d = unproject_from_face(v0.x, v0.y, u_axis, v_axis, origin);
                            pts.push(vec3(p3d.x, p3d.y, finish_z));
                        }
                        if pts.is_empty() { continue; }

                        let start_pt = pts[0];
                        if first_floor {
                            let rapid_pt = vec3(start_pt.x, start_pt.y, safe_z);
                            if (cursor - rapid_pt).magnitude() > 0.001 {
                                moves.push(ToolpathMove { from: cursor, to: rapid_pt, is_rapid: true, is_entry: false });
                                cursor = rapid_pt;
                            }
                            let plunge = vec3(start_pt.x, start_pt.y, finish_z);
                            moves.push(ToolpathMove { from: cursor, to: plunge, is_rapid: false, is_entry: false });
                            cursor = plunge;
                            first_floor = false;
                        } else {
                            let lift = vec3(cursor.x, cursor.y, skim_z);
                            moves.push(ToolpathMove { from: cursor, to: lift, is_rapid: false, is_entry: false });
                            let traverse = vec3(start_pt.x, start_pt.y, skim_z);
                            moves.push(ToolpathMove { from: lift, to: traverse, is_rapid: false, is_entry: false });
                            let drop = vec3(start_pt.x, start_pt.y, finish_z);
                            moves.push(ToolpathMove { from: traverse, to: drop, is_rapid: false, is_entry: false });
                            cursor = drop;
                        }

                        for pt in pts.iter().skip(1) {
                            moves.push(ToolpathMove { from: cursor, to: *pt, is_rapid: false, is_entry: false });
                            cursor = *pt;
                        }
                    }
                }

                if !moves.is_empty() {
                    let retract = vec3(cursor.x, cursor.y, safe_z);
                    moves.push(ToolpathMove { from: cursor, to: retract, is_rapid: true, is_entry: false });
                }
            }
        }
    }

    println!("Adaptive: total {} moves", moves.len());
    moves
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
            let target_feed = if mov.is_entry {
                params.entry_feed_rate
            } else if is_plunge {
                params.plunge_rate
            } else {
                params.feed_rate
            };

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

