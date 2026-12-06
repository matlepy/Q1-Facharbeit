use boids::boid::Boid;
use boids::config::boundary::*;
use boids::config::parameters::Parameters;
use boids::debug_tools::warning_handler::WarningHandler;

//external crates
use log::{info, warn};
use macroquad::prelude::*;
use macroquad::ui::*;
use rayon::prelude::*;
use spart::geometry::EuclideanDistance;
use spart::geometry::Point3D;
use spart::octree::Octree;

#[macroquad::main("3D Boids")]
async fn main() {
    //used for warnings and info regarding boundaries -> WarningHandler
    let _env_log = env_logger::init();

    //currently configured here, TODO later by options in the ui
    let boundary_size = 1000.0;

    //variables for Simulation display 
    let camera_target = vec3(0.0, 0.0, 0.0);
    let cam_sensitivity: f32 = 0.5;
    let cam_radius: f32 = boundary_size * 1.9; //camera radius scales with boundary
    let mut cam_yaw = 0.0f32;
    let mut cam_pitch = 0.2f32;
    let boid_color = RED;

    

    //all options for boundaries, uncomment what you want to use
    //TODO will later be changeable through ui (single choice)
    /*
    let boundary = Sphere::new(vec3(0.0, 0.0, 0.0), boundary_size/2.0);
    */
    /*
    let boundary = BCube::new(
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
    let mut param = Parameters::default();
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

    //creating initial BOIDs for the Simulation in starting Range
    let starting_range = boundary_size/3.0;
    let mut boids: Vec<Boid> = vec![]; //Vec of all boids, where id = index
    //Octree that stores boid ids at their 3D positionsvery efficiently and makes calculation very efficient
    let mut tree: Octree<u16> = Octree::new(
        &boundary.cube,
        3 //capacity of Node before splitting
    ).unwrap(); //maybe unhandled error -> panic at runtime


    for i in 0..(param.boid_count as u16) {
        //random starting position in set limits
        let starting_pos = vec3(
            real_rand::random_range(-starting_range..starting_range) as f32,
            real_rand::random_range(-starting_range..starting_range) as f32,
            real_rand::random_range(-starting_range..starting_range) as f32,
        );
        //random starting velocity, Vmax/2 since sqrt(Vmax² + Vmax² + Vmax²) < Vmax
        let starting_vel = vec3(
            real_rand::random_range(-((param.max_velocity/2.) as i32)..((param.max_velocity/2.) as i32)) as f32,
            real_rand::random_range(-((param.max_velocity/2.) as i32)..((param.max_velocity/2.) as i32)) as f32,
            real_rand::random_range(-((param.max_velocity/2.) as i32)..((param.max_velocity/2.) as i32)) as f32,
        );

        boids.push(Boid::new(
            starting_pos,
            starting_vel,
            param.clone(),
            &warn_handler,
            i,
        ));
        let point: Point3D<u16> = Point3D::new(starting_pos.x as f64, starting_pos.y as f64, starting_pos.z as f64, Some(i));
        tree.insert(point);
    }

    //starting values for ui, so no feedback loop is created when changing max_velocity and max_force
    let start_v_max = param.max_velocity;
    let start_f_max = param.max_force;

    //main loop of Simulation, runs until programm is stopped
    loop {
        clear_background(BLACK);
        boundary.draw();

        //Used to make the camera move with LMB and mouse movement
        if is_mouse_button_down(MouseButton::Left) {
            cam_yaw += mouse_delta_position().x * cam_sensitivity;
            cam_pitch -= mouse_delta_position().y * cam_sensitivity;

            cam_pitch = cam_pitch.clamp(-1.5, 1.5);
        }

        let cam_x = camera_target.x + cam_radius * cam_pitch.cos() * cam_yaw.sin();
        let cam_y = camera_target.y + cam_radius * cam_pitch.sin();
        let cam_z = camera_target.z + cam_radius * cam_pitch.cos() * cam_yaw.cos();

        let camera = Camera3D {
            position: vec3(cam_x, cam_y, cam_z),
            target: camera_target,
            up: vec3(0.0, 0.1, 0.0),
            ..Default::default()
        };
        set_default_camera();
        set_camera(&camera);

        //keep track of the change in BOID count
        let prev_count = param.boid_count;
        
        //Settings ui to change parameters while the simulation is running
        widgets::Window::new(hash!("overlay"), vec2(0.0, 0.0), vec2(260.0, 225.0))
            .label("Parameters")
            .movable(false)
            .ui(&mut *root_ui(), |ui| {
                ui.slider(hash!("boid_count"), "Count", 10.0..500000.0, &mut param.boid_count);
                ui.slider(hash!("w_cohesion"), "Cohesion", 0.0..3.0, &mut param.cohesion_weight);
                ui.slider(hash!("w_alignment"), "Alignment", 0.0..3.0, &mut param.alignment_weight);
                ui.slider(hash!("w_separation"), "Separation", 0.0..3.0, &mut param.separation_weight);
                ui.slider(hash!("w_boundary"), "Boundary", 0.0..5.0, &mut param.boundary_weight);
                ui.slider(hash!("view_radius"), "View Radius", 0.0..boundary_size, &mut param.view_radius);
                ui.slider(hash!("view_angle"), "View Angle", 0.0..std::f32::consts::PI, &mut param.view_angle);
                ui.slider(hash!("max_velocity"), "Max Velocity", 0.0..start_v_max*1.5, &mut param.max_velocity);
                ui.slider(hash!("max_force"), "Max Force", 0.0..start_f_max*1.5, &mut param.max_force);
                ui.slider(hash!("safe_margin"), "Safe Margin", 0.0..boundary_size/2.5, &mut param.safe_margin);
                ui.slider(hash!("mass"), "Mass", 0.1..20.0, &mut param.mass);
            });
        
        //add or remove difference of BOID count to previous
        //explanation see above at ~73
        let diff = param.boid_count - prev_count;
        if diff > 1.0{
           for i in 0..(diff as u32){
            let starting_pos = vec3(
            real_rand::random_range(-starting_range..starting_range) as f32,
            real_rand::random_range(-starting_range..starting_range) as f32,
            real_rand::random_range(-starting_range..starting_range) as f32,
            );
            let starting_vel = vec3(
                real_rand::random_range(-10..10) as f32,
                real_rand::random_range(-10..10) as f32,
                real_rand::random_range(-10..10) as f32,
            );
            boids.push(Boid::new(
                starting_pos,
                starting_vel,
                param.clone(),
                &warn_handler,
                (param.boid_count+(i as f32)) as u16,
            ))
           } 
        } else if diff < -1.0 {
            for _ in 0..(diff.abs() as u32){
                boids.pop();
            }
        }
        /*
        DEPRECATED: old way of iterating through every boid while checking every other boid resulting in timecomplexity of O(n²)
        //updating BOIDs on previous version, since looping through and changing the same Vector is not possible -> removes any execution order, all boids are updatet simoultaniously
        let old_boids = boids.clone();
        //parallelization through rayon, since boids are updated based on previous state -> no data races
        boids.par_iter_mut().for_each(|b| {
            b.update(&old_boids, param, &boundary, &warn_handler);
        });

        */
        //new way of iterating through every boid while getting neighboring boids through octree, resulting in timecomplexity of O(n*log(n))
        //extremely efficient: old approach -> 5k max, current -> 500k+ (very dependent on hardware: R5 5600G (6C, 12T, 4.4GHz), 16GB DDR4, RX 7900GRE)
        let old_boids = boids.clone();
        //gets id of boids in range through Octree and then creates Vec from those ids to pass to the update function
        boids.par_iter_mut().for_each(|b| {
            let center: Point3D<u16> = Point3D::new(b.position.x as f64, b.position.y as f64, b.position.z as f64, Some(b.id));
            let neighbors = tree.range_search::<EuclideanDistance>(&center, param.view_radius as f64);
            let neighbor_boids = neighbors.par_iter().filter_map(|p| {
                let id = p.data?;
                old_boids.get(id as usize)
            }).collect::<Vec<&Boid>>();
            b.update(neighbor_boids, param, &boundary);
        }  
        );

        boids.iter().for_each(|b|
            b.draw(boid_color)
        );

        next_frame().await;
    }
}
