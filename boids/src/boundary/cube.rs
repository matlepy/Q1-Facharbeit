use super::{Boundary, BoundaryAction, BoundaryContext};
use macroquad::prelude::*;
use spart::geometry::Cube;

/// Simple Cube with no "hard" boundary. uses [Cube] for [spart::octree::Octree] calculations.
#[derive(Clone)]
pub struct BCube {
    origin: Vec3,
    size: f32,
}

impl BCube {
    pub fn new(origin: Vec3, size: f32) -> Self {
        BCube { origin, size }
    }
}

impl Boundary for BCube {
    /// calculates the distance to the nearest wall of the cube and returns a steering force away from it, if the boid is in the safe margin. If not, returns a zero vector.
    fn evaluate(&self, ctx: BoundaryContext) -> BoundaryAction {
        let boid_pos = ctx.position.to_array();
        let origin_pos = self.origin.to_array();

        let mut desired = ctx.velocity;
        let mut active = false;

        for i in 0..3 {
            let low = boid_pos[i] - origin_pos[i];
            let high = origin_pos[i] + self.size - boid_pos[i];

            let (dist, sign) = if low <= high { (low, 1.) } else { (high, -1.) };

            if dist < ctx.safe_margin {
                active = true;
                //scales with distance to wall, not just on/off on margin edge
                let t = 1. - (dist / ctx.safe_margin).clamp(0.0, 1.0);
                desired[i] = sign * t * ctx.max_velocity;
            }
        }

        if !active {
            return BoundaryAction::Steering(vec3(0., 0., 0.));
        }

        BoundaryAction::Steering((desired - ctx.velocity).clamp_length_max(ctx.max_force))
    }

    fn is_inside(&self, position: Vec3) -> bool {
        //determines if inside by checking the distance to all planes of the cube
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

    fn change_size(&mut self, new_size: f32) {
        self.size = new_size;
        self.origin = vec3(
            (-new_size / 2.0) + self.origin.x,
            (-new_size / 2.0) + self.origin.y,
            (-new_size / 2.0) + self.origin.z,
        );
    }

    // overrides default
    fn uses_force_and_margin(&self) -> bool {
        true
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
