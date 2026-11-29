use macroquad::prelude::Vec3;
use crate::config::boundary::*;
use log::{info, warn};

//Handler for debug info and warnings, to avoid cluttering the boid code with debug info and warnings.
pub struct WarningHandler<B: Boundary> {
    global_boundary: B,
    info: bool,
}

impl<B: Boundary> WarningHandler<B> {
    pub fn new(boundary: B, info: bool) -> Self {
        WarningHandler {
            global_boundary: boundary,
            info,
        }
    }

    pub fn check(&self, id: u16, boid_pos: Vec3, inside_boundary: bool) -> bool {

        if self.global_boundary.is_inside(boid_pos) && inside_boundary == false {
            //info and warning only when boid changes from inside to outside or vice versa
            if self.info {
                info!("boid {} is in boundary", id);
            }
            return true;
        } else if !self.global_boundary.is_inside(boid_pos) && inside_boundary == true {
            warn!("boid {} is not in boundary", id);
            return false;
        } else {
            return inside_boundary;
        }
    }
}
