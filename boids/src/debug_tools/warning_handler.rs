use crate::boundary::*;
use log::{info, warn};
use macroquad::prelude::Vec3;

//Handler for debug info and warnings, to avoid cluttering the boid code with debug info and warnings.
pub struct WarningHandler {
    info: bool,
}

impl WarningHandler {
    pub fn new(info: bool) -> Self {
        WarningHandler { info }
    }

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
