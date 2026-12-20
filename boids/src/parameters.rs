//! The [`Parameters`] struct with all adjustable values.

use macroquad::time::get_frame_time;

/// All values that control the simulation.
///
/// The simulation and every boid share these values. The UI can change most
/// of them while the simulation is running.
///
/// A good starting point is a separation weight that is larger than the
/// alignment and cohesion weights.
#[derive(Copy, Clone)]
pub struct Parameters {
    /// Number of boids in the simulation.
    pub boid_count: f32,
    /// Weight of the cohesion rule.
    pub cohesion_weight: f32,
    /// Weight of the alignment rule.
    pub alignment_weight: f32,
    /// Weight of the separation rule.
    pub separation_weight: f32,
    /// Weight of the boundary force.
    pub boundary_weight: f32,
    /// Distance from a wall where the boundary force starts.
    pub safe_margin: f32,
    /// Time between two simulation steps in seconds.
    ///
    /// The default value is the current frame time.
    pub time_step: f32,
    /// Radius in which a boid can see other boids.
    pub view_radius: f32,
    /// Radius for the separation rule. Should be smaller than [`Parameters::view_radius`].
    pub sep_radius: f32,
    /// Half the view angle of a boid in radians.
    ///
    /// A boid sees another boid if the angle between its velocity and the
    /// direction to the other boid is smaller than this value.
    pub view_angle: f32,
    /// Maximum speed of a boid.
    pub max_velocity: f32,
    /// Maximum steering force of a boid.
    pub max_force: f32,
    /// Mass of a boid. A higher mass makes the boid slower to turn.
    pub mass: f32,
}

impl Default for Parameters {
    /// Creates a set of parameters that gives a stable simulation.
    fn default() -> Self {
        Self {
            boid_count: 175.0,
            cohesion_weight: 1.,
            alignment_weight: 1.,
            separation_weight: 1.5,
            boundary_weight: 4.0,
            safe_margin: 12.0,
            time_step: get_frame_time(),
            view_radius: 70.0,
            sep_radius: 12.0,
            view_angle: std::f32::consts::PI * 0.43,
            max_velocity: 22.0,
            max_force: 55.0,
            mass: 2.5,
        }
    }
}
