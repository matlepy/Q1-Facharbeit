//! Boundaries that keep boids inside the visible area.
//!
//! A boundary implements the [`Boundary`] trait. [`cube::BCube`] pushes boids
//! away from the walls, while [`wrapping::WrappingCube`] moves them to the
//! opposite side.

pub mod cube;
pub mod wrapping;

use macroquad::prelude::*;
use spart::geometry::Cube;

/// The result of a boundary check.
///
/// A boundary can either steer a boid or move it to a new position.
pub enum BoundaryAction {
    /// A steering force that points away from the boundary.
    Steering(Vec3),
    /// A new position on the other side of the boundary.
    Wrap(Vec3),
}

/// The data a boundary needs to check one boid.
///
/// The struct is filled by [`crate::boid::Boid::calc_next_velocity`] and
/// passed to [`Boundary::evaluate`].
pub struct BoundaryContext {
    /// Current position of the boid.
    pub position: Vec3,
    /// Current velocity of the boid.
    pub velocity: Vec3,
    /// Distance from a wall where the boundary force starts.
    pub safe_margin: f32,
    /// Maximum speed of the boid.
    pub max_velocity: f32,
    /// Maximum steering force of the boid.
    pub max_force: f32,
}

/// Common interface for all boundaries.
///
/// The simulation only uses this trait, so boundaries can be exchanged
/// without changing the simulation code.
pub trait Boundary {
    /// Checks one boid and returns the boundary action for it.
    fn evaluate(&self, ctx: BoundaryContext) -> BoundaryAction;

    /// Returns `true` if `position` is inside the boundary.
    fn is_inside(&self, position: Vec3) -> bool;

    /// Draws the boundary.
    fn draw(&self);

    /// Changes the size of the boundary.
    fn change_size(&mut self, new_size: f32);

    /// Returns the boundary as a [`Cube`] for the octree.
    fn spart_cube(&self) -> Cube;

    /// Returns the side length of the boundary.
    fn get_size(&self) -> f32;

    /// Returns `true` if the boundary uses a steering force and a safe margin.
    ///
    /// The UI uses this value to show or hide the boundary sliders.
    fn uses_force_and_margin(&self) -> bool {
        false
    }
}
