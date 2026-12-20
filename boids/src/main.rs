use boids::boundary::cube::*;
use boids::boundary::wrapping::*;
use boids::parameters::Parameters;
use boids::simulation::Simulation;
use boids::warning_handler::WarningHandler;

use macroquad::prelude::*;

#[cfg(all(feature = "direction-based", feature = "vector-based"))]
compile_error!("Features 'direction-based' and 'vector-based' are not compatible. Choose one!");

#[cfg(not(any(feature = "direction-based", feature = "vector-based")))]
compile_error!("There needs to be one Feature of 'direction-based' or 'vector-based' active!");

#[macroquad::main("3D Boids")]
async fn main() {
    //used for warnings and info regarding boundaries -> WarningHandler
    let _env_log = env_logger::init();

    let boundary_size: f32 = 280.0;
    //all options for boundaries, uncomment what you want to use
    /*
    let mut boundary = BCube::new(
        vec3(
            -boundary_size / 2.0,
            -boundary_size / 2.0,
            -boundary_size / 2.0,
        ),
        boundary_size,
    );
    */
    //*
    let boundary = WrappingCube::new(
        vec3(
            -boundary_size / 2.0,
            -boundary_size / 2.0,
            -boundary_size / 2.0,
        ),
        boundary_size,
    );
    //*/
    let warn_handler = WarningHandler::new(false);

    //All Parameters essential to the Simulations, except for the boundary. Mostly focuses on BOID individial configuration
    let parameter = Parameters::default();
    /* optional custom Parameters
    Parameters {
        // used to easily modify parameters for later testing
        boid_count: 100.0,
        cohesion_weight: 1.0,
        alignment_weight: 1.5,
        separation_weight: 1.,
        boundary_weight: 1.,
        safe_margin: 15.0,
        time_step: get_frame_time(),
        view_radius: 25.0,
        view_angle: std::f32::consts::PI,
        max_velocity: 5.0,
        max_force: 10.0,
        mass: 1.0,
    };*/

    let mut simulation = Simulation::new(boundary, parameter, &warn_handler);

    loop {
        clear_background(BLACK);
        simulation.update_camera();

        simulation.draw_all();

        simulation.draw_ui();

        simulation.sync_boid_count();

        simulation.step();

        next_frame().await;
    }
}
