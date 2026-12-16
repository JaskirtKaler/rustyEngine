//! Convert a Blender export once before packaging it with the simulator.
use rusty_engine::{
    materials::MaterialRegistry,
    robotics::{MK1, Robot},
};
use std::process::ExitCode;

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let path = args.next().unwrap_or_else(|| MK1.into());
    if args.next().is_some() {
        eprintln!("Usage: import_robot [PATH/robot.toml]");
        return ExitCode::FAILURE;
    }
    match Robot::compile(&path, MaterialRegistry::reference()) {
        Ok(file) => {
            println!("Wrote {}", rusty_engine::files::label(&file));
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}
