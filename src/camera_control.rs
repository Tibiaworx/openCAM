use three_d::*;
use eframe::egui;

pub struct SolidWorksControl {
    pub target: Vec3,
    pub min_distance: f32,
    pub max_distance: f32,
    pub drag_active: bool,
}

impl SolidWorksControl {
    pub fn new(target: Vec3, min_distance: f32, max_distance: f32) -> Self {
        Self {
            target,
            min_distance,
            max_distance,
            drag_active: false,
        }
    }

    // Use Rect for explicit bounds check
    pub fn update(&mut self, camera: &mut Camera, ui: &mut egui::Ui, viewport_rect: egui::Rect) {
        let input = ui.input(|i| i.clone());
        
        let pointer_pos = input.pointer.hover_pos();
        let hovered = if let Some(pos) = pointer_pos {
            viewport_rect.contains(pos)
        } else {
            false
        };
        
        // DEBUG
        // println!("Manual Hover: {}, Rect: {:?}, Pointer: {:?}", hovered, viewport_rect, pointer_pos);

        let mut camera_changed = false;
        
        // Handle Zoom
        if hovered {
            let scroll = input.smooth_scroll_delta.y + input.raw_scroll_delta.y;
            if scroll.abs() > 0.0 {
                let dist = camera.position().distance(self.target);
                
                // Increase zoom feel
                let zoom_factor = 1.0 - scroll * 0.002; 
                let new_dist = (dist * zoom_factor).max(0.1); 
                
                if (new_dist - dist).abs() > 1e-4 {
                    let direction = (camera.position() - self.target).normalize();
                    let new_pos = self.target + direction * new_dist;
                    let up = *camera.up();
                    camera.set_view(new_pos, self.target, up);
                    camera_changed = true;
                }
            }
        }

        // Handle Rotate (MMB or RMB) and Pan (Ctrl + MMB)
        let interact = input.pointer.button_down(egui::PointerButton::Middle) 
                    || input.pointer.button_down(egui::PointerButton::Secondary);
        
        if interact {
            if hovered || self.drag_active {
                self.drag_active = true;
                
                let delta = input.pointer.delta(); 
                
                if delta.length_sq() > 0.0 {
                     // println!("Drag Delta: {:?}", delta);
                    if input.modifiers.ctrl {
                        // PAN
                        let right = camera.right_direction();
                        let up = camera.up();
                        let dist = camera.position().distance(self.target);
                        
                        let scale = dist * 0.002; 
                        
                        let motion = -right * delta.x * scale + up * delta.y * scale;
                        camera.translate(&motion);
                        self.target += motion;
                        camera_changed = true;
                    } else {
                        // ROTATE
                        // Orbit speed
                        let sensitivity = 0.5; 
                        let theta = delta.x * sensitivity;
                        let phi = delta.y * sensitivity;
                        
                        camera.rotate_around_with_fixed_up(&self.target, theta, phi);
                        camera_changed = true;
                    }
                }
            }
        } else {
            self.drag_active = false;
        }
    }
}
