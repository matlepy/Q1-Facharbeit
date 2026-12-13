//! Checks if boids leave the boundary and logs the result.

use crate::boundary::*;
use log::{info, warn};
use macroquad::prelude::Vec3;

/// Logs when a boid moves into or out of the boundary.
///
/// The handler gets the last state from the caller. This way it can log only
/// when the state changes, and not on every frame.
pub struct WarningHandler {
    /// If `true`, a boid that moves back inside is also logged.
    info: bool,
}

impl WarningHandler {
    /// Creates a new handler.
    ///
    /// Set `info` to `true` to log when a boid moves back inside the boundary.
    pub fn new(info: bool) -> Self {
        WarningHandler { info }
    }

    /// Checks the position of one boid.
    ///
    /// The method logs a warning when the boid leaves the boundary. When
    /// `info` is `true`, it also logs when the boid comes back inside.
    ///
    /// Returns the new `inside_boundary` state.
    pub fn check<B: Boundary>(
        &self,
        id: u16,
        boid_pos: Vec3,
        inside_boundary: bool,
        boundary: &B,
    ) -> bool {
        if boundary.is_inside(boid_pos) && !inside_boundary {
            //info and warning only when boid changes from inside to outside or vice versa
            if self.info {
                info!("boid {} is in boundary", id);
            }
            true
        } else if !boundary.is_inside(boid_pos) && inside_boundary {
            warn!("boid {} is not in boundary", id);
            false
        } else {
            inside_boundary
        }
    }
}
