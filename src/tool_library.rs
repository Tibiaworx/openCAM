use serde::{Serialize, Deserialize};
use std::path::{Path, PathBuf};
use anyhow::Result;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ToolType {
    Endmill,
    BallNose,
    BullNose,
    Drill,
    ChamferMill,
    FaceMill,
}

impl ToolType {
    pub fn label(&self) -> &'static str {
        match self {
            ToolType::Endmill => "Endmill",
            ToolType::BallNose => "Ball Nose",
            ToolType::BullNose => "Bull Nose",
            ToolType::Drill => "Drill",
            ToolType::ChamferMill => "Chamfer Mill",
            ToolType::FaceMill => "Face Mill",
        }
    }

    pub fn all() -> &'static [ToolType] {
        &[
            ToolType::Endmill,
            ToolType::BallNose,
            ToolType::BullNose,
            ToolType::Drill,
            ToolType::ChamferMill,
            ToolType::FaceMill,
        ]
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LibraryTool {
    pub name: String,
    pub tool_number: u32,
    pub tool_type: ToolType,
    pub diameter: f32,
    pub corner_radius: f32,
    pub flute_length: f32,
    pub num_flutes: u32,
    pub shank_diameter: f32,
    pub overall_length: f32,
}

impl Default for LibraryTool {
    fn default() -> Self {
        Self {
            name: "New Tool".to_string(),
            tool_number: 1,
            tool_type: ToolType::Endmill,
            diameter: 6.0,
            corner_radius: 0.0,
            flute_length: 25.0,
            num_flutes: 4,
            shank_diameter: 6.0,
            overall_length: 50.0,
        }
    }
}

impl From<&LibraryTool> for crate::toolpath::Tool {
    fn from(lt: &LibraryTool) -> Self {
        crate::toolpath::Tool {
            diameter: lt.diameter,
            corner_radius: lt.corner_radius,
            length: lt.flute_length,
            num_flutes: lt.num_flutes,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ToolLibrary {
    pub tools: Vec<LibraryTool>,
}

impl Default for ToolLibrary {
    fn default() -> Self {
        Self {
            tools: vec![
                LibraryTool {
                    name: "6mm Flat Endmill".to_string(),
                    tool_number: 1,
                    tool_type: ToolType::Endmill,
                    diameter: 6.0,
                    corner_radius: 0.0,
                    flute_length: 25.0,
                    num_flutes: 4,
                    shank_diameter: 6.0,
                    overall_length: 50.0,
                },
                LibraryTool {
                    name: "3mm Ball Nose".to_string(),
                    tool_number: 2,
                    tool_type: ToolType::BallNose,
                    diameter: 3.0,
                    corner_radius: 1.5,
                    flute_length: 15.0,
                    num_flutes: 2,
                    shank_diameter: 3.0,
                    overall_length: 38.0,
                },
                LibraryTool {
                    name: "10mm Bull Nose".to_string(),
                    tool_number: 3,
                    tool_type: ToolType::BullNose,
                    diameter: 10.0,
                    corner_radius: 2.0,
                    flute_length: 30.0,
                    num_flutes: 3,
                    shank_diameter: 10.0,
                    overall_length: 75.0,
                },
            ],
        }
    }
}

impl ToolLibrary {
    pub fn default_path() -> PathBuf {
        if let Ok(exe) = std::env::current_exe() {
            if let Some(dir) = exe.parent() {
                return dir.join("tool_library.json");
            }
        }
        PathBuf::from("tool_library.json")
    }

    pub fn load(path: &Path) -> Result<Self> {
        let file = std::fs::File::open(path)?;
        let reader = std::io::BufReader::new(file);
        let lib: ToolLibrary = serde_json::from_reader(reader)?;
        Ok(lib)
    }

    pub fn load_or_default() -> Self {
        let path = Self::default_path();
        match Self::load(&path) {
            Ok(lib) => {
                println!("Loaded tool library from {:?} ({} tools)", path, lib.tools.len());
                lib
            }
            Err(_) => {
                println!("No tool library found at {:?}, using defaults", path);
                let lib = Self::default();
                let _ = lib.save(&path);
                lib
            }
        }
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        let file = std::fs::File::create(path)?;
        let writer = std::io::BufWriter::new(file);
        serde_json::to_writer_pretty(writer, self)?;
        Ok(())
    }

    pub fn auto_save(&self) {
        let path = Self::default_path();
        if let Err(e) = self.save(&path) {
            eprintln!("Failed to save tool library: {}", e);
        }
    }

    pub fn export_tool(tool: &LibraryTool, path: &Path) -> Result<()> {
        let file = std::fs::File::create(path)?;
        let writer = std::io::BufWriter::new(file);
        serde_json::to_writer_pretty(writer, tool)?;
        Ok(())
    }

    pub fn import_tool(path: &Path) -> Result<LibraryTool> {
        let file = std::fs::File::open(path)?;
        let reader = std::io::BufReader::new(file);
        let tool: LibraryTool = serde_json::from_reader(reader)?;
        Ok(tool)
    }

    pub fn next_tool_number(&self) -> u32 {
        self.tools.iter().map(|t| t.tool_number).max().unwrap_or(0) + 1
    }
}

/// Draw a 2D side-profile of the tool using egui's Painter.
pub fn draw_tool_profile(ui: &mut eframe::egui::Ui, tool: &LibraryTool) {
    use eframe::egui::{self, Color32, Stroke, Pos2, Rect, Vec2};

    let desired_size = egui::vec2(ui.available_width().min(220.0), 160.0);
    let (response, painter) = ui.allocate_painter(desired_size, egui::Sense::hover());
    let rect = response.rect;

    let bg = Color32::from_rgb(35, 35, 40);
    painter.rect_filled(rect, 4.0, bg);

    let margin = 12.0;
    let draw_rect = Rect::from_min_max(
        Pos2::new(rect.min.x + margin, rect.min.y + margin),
        Pos2::new(rect.max.x - margin, rect.max.y - margin - 14.0),
    );

    let total_height = tool.overall_length.max(tool.flute_length + 5.0);
    let max_width = tool.diameter.max(tool.shank_diameter);

    let scale_y = draw_rect.height() / total_height;
    let scale_x = draw_rect.width() / (max_width * 1.4);
    let scale = scale_y.min(scale_x);

    let cx = draw_rect.center().x;
    let bottom_y = draw_rect.max.y;

    let r = tool.diameter * 0.5 * scale;
    let fl = tool.flute_length * scale;
    let sr = tool.shank_diameter * 0.5 * scale;
    let ol = tool.overall_length * scale;
    let cr = tool.corner_radius.min(tool.diameter * 0.5) * scale;

    let shank_len = (ol - fl).max(0.0);

    let flute_color = Color32::from_rgb(140, 160, 180);
    let shank_color = Color32::from_rgb(100, 110, 120);
    let outline_color = Color32::from_rgb(200, 210, 220);
    let outline = Stroke::new(1.5, outline_color);
    let dim_color = Color32::from_rgb(180, 180, 100);

    // Build profile polygon points
    let mut points: Vec<Pos2> = Vec::new();

    let tip_y = bottom_y;
    let flute_top_y = bottom_y - fl;
    let shank_top_y = bottom_y - ol.min(draw_rect.height());

    match tool.tool_type {
        ToolType::BallNose => {
            let ball_r = r;
            let arc_steps = 16;
            for i in 0..=arc_steps {
                let angle = std::f32::consts::PI * (i as f32 / arc_steps as f32);
                let px = cx - ball_r * angle.cos();
                let py = tip_y - ball_r + ball_r * (1.0 - angle.sin());
                points.push(Pos2::new(px, py));
            }
            // Up right side of flute
            points.push(Pos2::new(cx + r, flute_top_y));
            // Shank right
            if shank_len > 0.0 {
                points.push(Pos2::new(cx + sr, flute_top_y));
                points.push(Pos2::new(cx + sr, shank_top_y));
                points.push(Pos2::new(cx - sr, shank_top_y));
                points.push(Pos2::new(cx - sr, flute_top_y));
            } else {
                points.push(Pos2::new(cx + r, shank_top_y));
                points.push(Pos2::new(cx - r, shank_top_y));
            }
            // Down left side of flute
            points.push(Pos2::new(cx - r, flute_top_y));
        }
        ToolType::Drill => {
            let tip_half_angle: f32 = 59.0_f32.to_radians(); // 118 deg point = 59 deg half
            let point_height = r / tip_half_angle.tan();
            let point_bottom = tip_y;
            let point_top = tip_y - point_height;
            points.push(Pos2::new(cx, point_bottom));
            points.push(Pos2::new(cx + r, point_top));
            points.push(Pos2::new(cx + r, flute_top_y));
            if shank_len > 0.0 {
                points.push(Pos2::new(cx + sr, flute_top_y));
                points.push(Pos2::new(cx + sr, shank_top_y));
                points.push(Pos2::new(cx - sr, shank_top_y));
                points.push(Pos2::new(cx - sr, flute_top_y));
            } else {
                points.push(Pos2::new(cx + r, shank_top_y));
                points.push(Pos2::new(cx - r, shank_top_y));
            }
            points.push(Pos2::new(cx - r, flute_top_y));
            points.push(Pos2::new(cx - r, point_top));
        }
        ToolType::ChamferMill => {
            let chamfer_height = r * 0.8;
            points.push(Pos2::new(cx, tip_y));
            points.push(Pos2::new(cx + r, tip_y - chamfer_height));
            points.push(Pos2::new(cx + r, flute_top_y));
            if shank_len > 0.0 {
                points.push(Pos2::new(cx + sr, flute_top_y));
                points.push(Pos2::new(cx + sr, shank_top_y));
                points.push(Pos2::new(cx - sr, shank_top_y));
                points.push(Pos2::new(cx - sr, flute_top_y));
            } else {
                points.push(Pos2::new(cx + r, shank_top_y));
                points.push(Pos2::new(cx - r, shank_top_y));
            }
            points.push(Pos2::new(cx - r, flute_top_y));
            points.push(Pos2::new(cx - r, tip_y - chamfer_height));
        }
        _ => {
            // Endmill, BullNose, FaceMill — rectangular with optional corner radius
            if cr > 0.5 {
                let arc_steps = 8;
                // Bottom-left corner arc
                let arc_cx_l = cx - r + cr;
                let arc_cy = tip_y - cr;
                for i in 0..=arc_steps {
                    let angle = std::f32::consts::FRAC_PI_2 * (1.0 - i as f32 / arc_steps as f32);
                    let px = arc_cx_l - cr * angle.cos();
                    let py = arc_cy + cr * angle.sin();
                    points.push(Pos2::new(px, py));
                }
                // Bottom-right corner arc
                let arc_cx_r = cx + r - cr;
                for i in 0..=arc_steps {
                    let angle = std::f32::consts::FRAC_PI_2 * (i as f32 / arc_steps as f32);
                    let px = arc_cx_r + cr * angle.cos();
                    let py = arc_cy + cr * angle.sin();
                    points.push(Pos2::new(px, py));
                }
            } else {
                points.push(Pos2::new(cx - r, tip_y));
                points.push(Pos2::new(cx + r, tip_y));
            }
            // Up right side
            points.push(Pos2::new(cx + r, flute_top_y));
            if shank_len > 0.0 {
                points.push(Pos2::new(cx + sr, flute_top_y));
                points.push(Pos2::new(cx + sr, shank_top_y));
                points.push(Pos2::new(cx - sr, shank_top_y));
                points.push(Pos2::new(cx - sr, flute_top_y));
            } else {
                points.push(Pos2::new(cx + r, shank_top_y));
                points.push(Pos2::new(cx - r, shank_top_y));
            }
            points.push(Pos2::new(cx - r, flute_top_y));
        }
    }

    // Draw shank fill
    if shank_len > 0.0 {
        let shank_rect = Rect::from_min_max(
            Pos2::new(cx - sr, shank_top_y),
            Pos2::new(cx + sr, flute_top_y),
        );
        painter.rect_filled(shank_rect, 0.0, shank_color);
    }

    // Draw flute body as filled polygon
    if points.len() >= 3 {
        // Separate out just the flute portion for fill
        painter.add(egui::Shape::convex_polygon(points.clone(), flute_color, outline));
    }

    // Centerline (dashed)
    let dash_len = 4.0;
    let gap_len = 3.0;
    let mut y = shank_top_y;
    while y < tip_y {
        let end_y = (y + dash_len).min(tip_y);
        painter.line_segment(
            [Pos2::new(cx, y), Pos2::new(cx, end_y)],
            Stroke::new(0.5, Color32::from_rgb(255, 100, 100)),
        );
        y = end_y + gap_len;
    }

    // Dimension labels
    let font = egui::FontId::proportional(10.0);

    // Diameter label at bottom
    let dia_text = format!("D{:.1}", tool.diameter);
    painter.text(
        Pos2::new(cx, rect.max.y - 6.0),
        egui::Align2::CENTER_CENTER,
        dia_text,
        font.clone(),
        dim_color,
    );

    // Flute length label on right
    if fl > 20.0 {
        let fl_text = format!("{:.0}mm", tool.flute_length);
        painter.text(
            Pos2::new(cx + r + 8.0, (tip_y + flute_top_y) * 0.5),
            egui::Align2::LEFT_CENTER,
            fl_text,
            font.clone(),
            dim_color,
        );
    }

    // Tool type label at top
    painter.text(
        Pos2::new(cx, rect.min.y + 8.0),
        egui::Align2::CENTER_CENTER,
        tool.tool_type.label(),
        font,
        Color32::from_rgb(200, 200, 200),
    );
}
