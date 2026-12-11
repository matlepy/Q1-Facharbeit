use crate::boid::Boid;
use crate::boundary::*;
use crate::config::parameters::Parameters;
use crate::debug_tools::warning_handler::WarningHandler;

//external crates
use log::{info, warn};
use macroquad::prelude::*;
use macroquad::ui::*;
use rayon::prelude::*;
use spart::geometry::EuclideanDistance;
use spart::geometry::Point3D;
use spart::octree::Octree;

const SPAWN_RANGE_FACTOR: f32 = 0.333; //relative to boundary_size
const BOID_COLOR: Color = RED;

pub struct Simulation<'a, B: Boundary + Sync> {
    boundary: B,
    boundary_size: f32,
    parameter: Parameters,
    octree: Octree<u16>,
    boids: Vec<Boid<'a>>,
    warn_handler: &'a WarningHandler,
    cam_yaw: f32,
    cam_pitch: f32,
    start: (f32, f32), //(start_max_velocity, start_max_force)
    spawn_direction: Vec3,
}

impl<'a, B: Boundary + Sync> Simulation<'a, B> {
    pub fn new(boundary: B, parameter: Parameters, warn_handler: &'a WarningHandler) -> Self {
        let boundary_size = boundary.get_size();
        let octree = Octree::new(&boundary.spart_cube(), 3).unwrap();
        let spawn_direction = vec3(1., 1., 1.) * parameter.max_velocity * 0.75;

        let mut sim = Simulation {
            boundary,
            boundary_size,
            parameter,
            octree,
            boids: vec![],
            warn_handler,
            cam_yaw: 0.0,
            cam_pitch: 0.2,
            start: (parameter.max_velocity, parameter.max_force),
            spawn_direction,
        };

        sim.sync_boid_count();

        sim
    }

    fn spawn_range(&self) -> f32 {
        self.boundary_size * SPAWN_RANGE_FACTOR
    }
    /// random 3D point
    fn random_position(range: f32) -> Vec3 {
        vec3(
            real_rand::random_range(-range..range),
            real_rand::random_range(-range..range),
            real_rand::random_range(-range..range),
        )
    }

    /// random 3D point with space between boids
    fn random_spaced_position(&self, min_dist: f32) -> Vec3 {
        const MAX_SPAWN_TRIES: u16 = 100;
        let min_sq = min_dist * min_dist;
        let range = self.spawn_range();
        let mut best = Self::random_position(range);
        let mut best_sq = f32::NEG_INFINITY;

        for _ in 0..MAX_SPAWN_TRIES {
            let candidate = Self::random_position(range);
            let closest_sq = self
                .boids
                .iter()
                .map(|b| b.position.distance_squared(candidate))
                .fold(f32::INFINITY, f32::min);

            if closest_sq >= min_sq {
                return candidate;
            }
            if closest_sq > best_sq {
                best_sq = closest_sq;
                best = candidate;
            }
        }

        warn!("Kein freier Startplatz gefunden (Dichte zu hoch), nutze besten Kandidaten");
        best
    }

    fn random_start_velocity(&self) -> Vec3 {
        let max_diversion = 0.25;
        let deviation = max_diversion * self.parameter.max_velocity;
        self.spawn_direction
            + vec3(
                real_rand::random_range(-deviation..deviation),
                real_rand::random_range(-deviation..deviation),
                real_rand::random_range(-deviation..deviation),
            )
    }

    fn spawn_boid(&mut self) {
        let starting_pos = self.random_spaced_position(self.parameter.sep_radius * 1.3);

        let starting_vel = self.random_start_velocity();

        let id = self.boids.len() as u16;
        self.boids.push(Boid::new(
            starting_pos,
            starting_vel,
            self.parameter,
            self.warn_handler,
            id,
        ))
    }

    pub fn sync_boid_count(&mut self) {
        let target = self.parameter.boid_count.round() as usize;

        while self.boids.len() < target {
            self.spawn_boid();
        }
        while self.boids.len() > target {
            self.boids.pop();
        }
    }

    pub fn rebuild_tree(&mut self) {
        self.octree = Octree::new(&self.boundary.spart_cube(), 3).unwrap();
        for b in &self.boids {
            self.octree.insert(Point3D::new(
                b.position.x as f64,
                b.position.y as f64,
                b.position.z as f64,
                Some(b.id),
            ));
        }
    }

    fn rebuild_boundary(&mut self) {
        self.boundary.change_size(self.boundary_size);
    }

    pub fn step(&mut self) {
        self.rebuild_tree();
        let old_boids = self.boids.clone();

        self.boids.par_iter_mut().for_each(|b| {
            let position: Point3D<u16> = Point3D::new(
                b.position.x as f64,
                b.position.y as f64,
                b.position.z as f64,
                Some(b.id),
            );

            let neighbor_ids = self
                .octree
                .range_search::<EuclideanDistance>(&position, self.parameter.view_radius as f64);

            let neighbor_boids = neighbor_ids
                .par_iter()
                .filter_map(|b| {
                    let id = b.data?;
                    old_boids.get(id as usize)
                })
                .collect::<Vec<&Boid>>();

            b.update(neighbor_boids, self.parameter, &self.boundary);
        });
    }

    pub fn draw_all(&self) {
        self.boundary.draw();

        self.boids.iter().for_each(|b| {
            b.draw(BOID_COLOR);
        })
    }

    pub fn update_camera(&mut self) {
        let camera_target = vec3(0.0, 0.0, 0.0);
        let cam_sensitivity: f32 = 0.5;

        if is_mouse_button_down(MouseButton::Left) {
            self.cam_yaw += mouse_delta_position().x * cam_sensitivity;
            self.cam_pitch -= mouse_delta_position().y * cam_sensitivity;

            self.cam_pitch = self.cam_pitch.clamp(-1.5, 1.5);
        }

        let cam_radius = self.boundary_size * 1.9;
        let cam_x = camera_target.x + cam_radius * self.cam_pitch.cos() * self.cam_yaw.sin();
        let cam_y = camera_target.y + cam_radius * self.cam_pitch.sin();
        let cam_z = camera_target.z + cam_radius * self.cam_pitch.cos() * self.cam_yaw.cos();

        let camera = Camera3D {
            position: vec3(cam_x, cam_y, cam_z),
            target: camera_target,
            up: vec3(0.0, 0.1, 0.0),
            ..Default::default()
        };
        set_default_camera();
        set_camera(&camera);
    }

    pub fn draw_ui(&mut self) {
        //Settings ui to change parameters while the simulation is running
        widgets::Window::new(hash!("overlay"), vec2(0.0, 0.0), vec2(260.0, 250.0))
            .label("Parameters")
            .movable(false)
            .ui(&mut root_ui(), |ui| {
                ui.slider(
                    hash!("boid_count"),
                    "Count",
                    10.0..1000.0,
                    &mut self.parameter.boid_count,
                );
                ui.slider(
                    hash!("boundary_size"),
                    "Boundary Size",
                    10.0..1000.0,
                    &mut self.boundary_size,
                );
                ui.slider(
                    hash!("w_cohesion"),
                    "Cohesion",
                    0.0..3.0,
                    &mut self.parameter.cohesion_weight,
                );
                ui.slider(
                    hash!("w_alignment"),
                    "Alignment",
                    0.0..3.0,
                    &mut self.parameter.alignment_weight,
                );
                ui.slider(
                    hash!("w_separation"),
                    "Separation",
                    0.0..3.0,
                    &mut self.parameter.separation_weight,
                );
                if self.boundary.uses_force_and_margin() {
                    ui.slider(
                        hash!("w_boundary"),
                        "Boundary",
                        0.0..5.0,
                        &mut self.parameter.boundary_weight,
                    );
                    ui.slider(
                        hash!("safe_margin"),
                        "Safe Margin",
                        0.0..self.boundary_size / 2.5,
                        &mut self.parameter.safe_margin,
                    );
                }
                ui.slider(
                    hash!("view_radius"),
                    "View Radius",
                    0.0..self.boundary_size,
                    &mut self.parameter.view_radius,
                );
                ui.slider(
                    hash!("view_angle"),
                    "View Angle",
                    0.0..std::f32::consts::PI,
                    &mut self.parameter.view_angle,
                );
                ui.slider(
                    hash!("max_velocity"),
                    "Max Velocity",
                    0.1..self.start.0 * 1.5,
                    &mut self.parameter.max_velocity,
                );
                ui.slider(
                    hash!("max_force"),
                    "Max Force",
                    0.1..self.start.1 * 1.5,
                    &mut self.parameter.max_force,
                );

                ui.slider(hash!("mass"), "Mass", 0.1..20.0, &mut self.parameter.mass);
            });

        self.rebuild_boundary();
    }
}
