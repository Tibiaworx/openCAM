mod viewer;
mod loader;
mod camera_control;
mod topology;
mod cam_geometry;
mod toolpath;
mod tool_library;

use viewer::Viewer;

fn main() -> eframe::Result<()> {
    // Install panic hook for GUI crash debugging
    std::panic::set_hook(Box::new(|info| {
        use std::fs::File;
        use std::io::Write;
        if let Ok(mut file) = File::create("crash.log") {
            let _ = writeln!(file, "Crash: {:?}", info);
            if let Some(s) = info.payload().downcast_ref::<&str>() {
                 let _ = writeln!(file, "Payload: {}", s);
            } else if let Some(s) = info.payload().downcast_ref::<String>() {
                 let _ = writeln!(file, "Payload: {}", s);
            }
        }
    }));

    env_logger::init();
    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Glow,
        depth_buffer: 24, // Request 24-bit depth buffer
        ..Default::default()
    };
    eframe::run_native(
        "OpenCam Viewer V5 (Cage Mode)",
        options,
        Box::new(|cc| Box::new(Viewer::new(cc))),
    )
}
