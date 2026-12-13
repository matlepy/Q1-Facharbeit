//! A cube boundary that moves boids to the opposite side.

use super::{Boundary, BoundaryAction, BoundaryContext};
use macroquad::prelude::*;
use spart::geometry::Cube;

/// A cube boundary that wraps boids to the other side.
///
/// When a boid leaves the cube on one side, it appears on the opposite side.
pub struct WrappingCube {
    origin: Vec3,
    size: f32,
}

impl WrappingCube {
    /// Creates a cube with the given corner `origin` and side length `size`.
    ///
    /// # Examples
    ///
    /// ```
    /// use boids::boundary::wrapping::WrappingCube;
    /// use macroquad::prelude::vec3;
    ///
    /// let _boundary = WrappingCube::new(vec3(-50.0, -50.0, -50.0), 100.0);
    /// ```
    pub fn new(origin: Vec3, size: f32) -> Self {
        WrappingCube { origin, size }
    }
}

impl Boundary for WrappingCube {
    fn is_inside(&self, position: Vec3) -> bool {
        //same as regular Cube
        for (p, o) in position
            .to_array()
            .iter()
            .zip(self.origin.to_array().iter())
        {
            if p > &(o + self.size) || p < o {
                return false;
            }
        }

        true
    }

    /// Returns the new position on the opposite side of the cube.
    ///
    /// The new position is returned as [`BoundaryAction::Wrap`].
    fn evaluate(&self, ctx: BoundaryContext) -> BoundaryAction {
        //change position to other side of cube, guaranteeing BOIDs stay inside it
        let mut pos = ctx.position.to_array();
        for i in 0..3 {
            let low = self.origin.to_array()[i];
            let high = self.origin.to_array()[i] + self.size;

            pos[i] = if pos[i] < low {
                high
            } else if pos[i] > high {
                low
            } else {
                pos[i]
            };
        }
        BoundaryAction::Wrap(Vec3::from_array(pos))
    }

    fn change_size(&mut self, new_size: f32) {
        self.size = new_size;
        self.origin = vec3(-new_size / 2.0, -new_size / 2.0, -new_size / 2.0);
    }

    fn get_size(&self) -> f32 {
        self.size
    }

    fn spart_cube(&self) -> Cube {
        Cube {
            x: self.origin.x as f64,
            y: self.origin.y as f64,
            z: self.origin.z as f64,
            width: self.size as f64,
            height: self.size as f64,
            depth: self.size as f64,
        }
    }

    fn draw(&self) {
        draw_cube_wires(
            self.origin + self.size / 2.,
            vec3(self.size, self.size, self.size),
            DARKBLUE,
        );
    }
}
