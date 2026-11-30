use macroquad::prelude::*;
use crate::boid::Boid;

#[derive(Clone)]
pub struct Cube {
    origin: Vec3,
    size: f32,
}
#[derive(Clone)]
pub struct Sphere {
    center: Vec3,
    radius: f32,
}

#[derive(Clone)]
pub struct WrappingCube {
    origin: Vec3,
    size: f32,
}

pub enum BoundaryAction {
    Steering(Vec3),
    Wrap(Vec3),
}

pub struct BoundaryContext {
    pub position: Vec3,
    pub velocity: Vec3,
    pub safe_margin: f32,
    pub max_velocity: f32,
    pub max_force: f32,
}
pub trait Boundary {
    fn evaluate(&self, safe_margin: f32, ctx: BoundaryContext) -> BoundaryAction;
    fn is_inside(&self, position: Vec3) -> bool;
    fn draw(&self);
    
}

impl Sphere {
    pub fn new(center: Vec3, radius: f32) -> Self {
        Sphere { center, radius }
    }
}
impl Boundary for Sphere {

    fn evaluate(&self, safe_margin: f32, ctx: BoundaryContext) -> BoundaryAction {
        
        let to_boid = ctx.position - self.center;
        let distance_to_center = to_boid.length();
        let edge_distance = self.radius - distance_to_center;

        //if BOID is in outer margin, force to the center is returned
        if edge_distance >= safe_margin {
            return BoundaryAction::Steering(vec3(0., 0., 0.));
        }
        let t = 1. - (edge_distance.max(0.0) / safe_margin).clamp(0.0, 1.0);
        let desired = (-to_boid / distance_to_center.max(1e-6)) * t * ctx.max_velocity;
        BoundaryAction::Steering((desired - ctx.velocity).clamp_length_max(ctx.max_force))
    }

    fn is_inside(&self, position: Vec3) -> bool {
        //determines if inside by checking if radius > distance to center
        if position.distance(self.center) > self.radius {
            return false;
        } else {
            return true;
        }
    }

    fn draw(&self) {
        draw_sphere_wires(self.center, self.radius, None, DARKBLUE);
    }
}

impl Cube {
    pub fn new(origin: Vec3, size: f32) -> Self {
        Cube { origin, size }
    }
}

impl Boundary for Cube {

    fn evaluate(&self, safe_margin: f32, ctx: BoundaryContext) -> BoundaryAction {
        // calculating distance to all planes of the cube and checking if they're in the margin
        let boid_pos = ctx.position.to_array();
        let origin_pos = self.origin.to_array();

        let mut desired = ctx.velocity;
        let mut active = false;

        for i in 0..3 {
            let low = boid_pos[i] - origin_pos[i];
            let high = origin_pos[i] + self.size - boid_pos[i];

            let (dist, sign) = if low <= high { (low, 1.) } else { (high, -1.) };

            if dist < safe_margin {
                active = true;
                //scales with distance to wall, not just on/off on margin edge
                let t = 1. - (dist / safe_margin).clamp(0.0, 1.0);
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

        return true;
    }

    fn draw(&self) {
        draw_cube_wires(
            self.origin + self.size / 2.,
            vec3(self.size, self.size, self.size),
            DARKBLUE,
        );
    }
}

//designed to releport BOIDS to the other end of the Cube, when outside
impl WrappingCube {
    pub fn new(origin: Vec3, size: f32) -> Self {
        WrappingCube { origin, size }
    }

    pub fn wrap(&self, boid: &mut Boid) {
        for i in 0..3 {
            let low = self.origin.to_array()[i];
            let high = self.origin.to_array()[i] + self.size;

            if boid.position.to_array()[i] < low {
                boid.position[i] = high;
            } else if boid.position.to_array()[i] > high {
                boid.position[i] = low;
            }
        }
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

        return true;
    }
    
    fn evaluate(&self, _safe_margin: f32, ctx: BoundaryContext) -> BoundaryAction {
        //change position to other side of cube, guaranteeing BOIDs stay inside it
        let mut pos = ctx.position.to_array();
        for i in 0..3 {
            let low = self.origin.to_array()[i];
            let high = self.origin.to_array()[i] + self.size;

            pos[i] = if pos[i] < low {high} else if pos[i] > high {low} else {pos[i]};
        }
        BoundaryAction::Wrap(Vec3::from_array(pos))
    }

    fn draw(&self) {
        draw_cube_wires(
            self.origin + self.size / 2.,
            vec3(self.size, self.size, self.size),
            DARKBLUE,
        );
    }
}