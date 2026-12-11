use super::{Boundary, BoundaryAction, BoundaryContext};
use macroquad::prelude::*;
use spart::geometry::Cube;

#[derive(Clone)]
pub struct WrappingCube {
    origin: Vec3,
    size: f32,
}

//designed to releport BOIDS to the other end of the Cube, when outside
impl WrappingCube {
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

    /// return the new position of the boid on the other side of the cube, to be applied with [WrappingCube::wrap].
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
