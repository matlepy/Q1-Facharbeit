pub mod cube;
pub mod wrapping;

use macroquad::prelude::*;
use spart::geometry::Cube;
/// used for communication between [Boid] and [Boundary],
/// makes wrapping boundaries ([WrappingCube]) and steering boundaries ([Sphere], [BCube]) interchangeable.
pub enum BoundaryAction {
    Steering(Vec3),
    Wrap(Vec3),
}

/// used for communication between [Boid] and [Boundary], contains all relevant information for the boundary evaluation, which is used in [calc_next_velocity]
pub struct BoundaryContext {
    pub position: Vec3,
    pub velocity: Vec3,
    pub safe_margin: f32,
    pub max_velocity: f32,
    pub max_force: f32,
}
/// Trait used for all boundaries, to make them interchangeable. All boundaries need to be drawable, check if they contain a boid and evaluate a [BoundaryAction] based on a [BoundaryContext].
pub trait Boundary {
    fn evaluate(&self, ctx: BoundaryContext) -> BoundaryAction;
    /// determines if a given position is inside the boundary. Used for debug and warning purposes.
    fn is_inside(&self, position: Vec3) -> bool;
    fn draw(&self);
    fn change_size(&mut self, new_size: f32);
    fn spart_cube(&self) -> Cube;
    fn get_size(&self) -> f32;
    fn uses_force_and_margin(&self) -> bool {
        false
    }
}
