//! Boid struct and implementation, containing all functions. Newer version for usage with [Octree]
use crate::boundary::*;
use crate::config::parameters::Parameters;
use crate::debug_tools::warning_handler::WarningHandler;

use macroquad::prelude::*;

#[derive(Clone)]
pub struct Boid<'a> {
    pub id: u16,
    pub position: Vec3,         //current 3D position
    pub current_velocity: Vec3, //current velocity value and 3D direction
    pub param: Parameters,
    pub inside_boundary: bool, //DEBUG bool to check if boid is inside boundary
    pub handler: &'a WarningHandler, //DEBUG handler for warnings and info regarding boundaries
}

impl<'a> Boid<'a> {
    /// Creates new Boid with given starting position, velocity and [Parameters]. A [WarningHandler] is used for debug.
    /// inside_boundary is true, since the starting position is assumed to be inside the boundary.
    pub fn new(
        starting_pos: Vec3,
        starting_vel: Vec3,
        param: Parameters,
        warning_handler: &'a WarningHandler,
        id: u16,
    ) -> Self {
        Boid {
            id,
            position: starting_pos,
            current_velocity: starting_vel,
            param,
            inside_boundary: true, //assuming starting position is inside boundary
            handler: warning_handler,
        }
    }

    /// creates a random vector in the range of -max_jitter..max_jitter
    /// this introduces slightly random movement for better natural movements
    #[cfg(feature = "jitter")]
    fn random_jitter(&self, max_jitter: f32) -> Vec3 {
        let jitter_x = real_rand::random_range(-max_jitter..max_jitter);
        let jitter_y = real_rand::random_range(-max_jitter..max_jitter);
        let jitter_z = real_rand::random_range(-max_jitter..max_jitter);
        vec3(jitter_x, jitter_y, jitter_z)
    }

    /// converts desired velocity by [calc_desired_cohesion], [calc_desired_alignment] and [calc_desired_separation] to a steering force,
    /// which is the difference between desired and current velocity, capped at max_force.
    fn calc_steering_force(&self, desired: Vec3) -> Vec3 {
        if desired.length_squared() < 1e-12 {
            return vec3(0., 0., 0.);
        }
        (desired - self.current_velocity).clamp_length_max(self.param.max_force)
    }

    /// calculates the angle between the boid's heading and vector to another boid, returns true if angle is smaller than view_angle
    fn in_view(&self, b: &Boid) -> bool {
        let diff = b.position - self.position;
        if self.current_velocity.length_squared() < 1e-12 || diff.length_squared() < 1e-12 {
            return true;
        }
        let alpha = self.current_velocity.angle_between(diff);
        alpha < self.param.view_angle
    }

    /// returns a [BoundaryContext] struct with all relevant information for the boundary evaluation, which is used in [calc_next_velocity]
    fn get_boundary_context(&self) -> BoundaryContext {
        BoundaryContext {
            position: self.position,
            velocity: self.current_velocity,
            safe_margin: self.param.safe_margin,
            max_velocity: self.param.max_velocity,
            max_force: self.param.max_force,
        }
    }

    //main functions for calculating desired velocity for each of the three rules of boids: cohesion, alignment and separation.
    /// calculates the desired velocity for cohesion, which is the direction towards the center of all other boids, scaled by max_velocity.
    fn calc_desired_cohesion(&self, boids: &Vec<&Boid>) -> Vec3 {
        //calculating center of all boids
        let mut count = 0;
        let mut sum = vec3(0.0, 0.0, 0.0);
        for b in boids {
            if b.id != self.id && self.in_view(b) {
                sum += b.position;
                count += 1;
            }
        }
        if count == 0 {
            return vec3(0., 0., 0.);
        }
        let center = sum / (count as f32);
        //Vector from boid to center of all boids multiplied by Vmax would be the optimal without restraints
        (center - self.position).normalize_or_zero() * self.param.max_velocity
    }
    /// calculates the desired velocity for alignment, which is the average direction of all other boids, scaled by max_velocity.
    fn calc_desired_alignment(&self, boids: &Vec<&Boid>) -> Vec3 {
        //calculating average normalized direction of every boid
        let mut count = 0;
        let mut sum: Vec3 = vec3(0.0, 0.0, 0.0);
        for b in boids {
            if b.id != self.id && self.in_view(b) {
                sum += b.current_velocity.normalize_or_zero();
                count += 1;
            }
        }
        if count == 0 {
            return vec3(0., 0., 0.);
        }
        let avg_velocity = sum / (count as f32);
        //desired is the average direction of each boid multiplied by Vmax, beeing optimal without restraints
        avg_velocity.normalize_or_zero() * self.param.max_velocity
    }
    /// calculates the desired velocity for separation, which is the average direction away from all other boids, scaled by max_velocity.
    fn calc_desired_separation(&self, boids: &Vec<&Boid>) -> Vec3 {
        //calculating the avg of vectors pointiung away from other boids scaling with distance
        let mut count = 0;
        let mut sum: Vec3 = vec3(0.0, 0.0, 0.0);
        for b in boids {
            if b.id != self.id
                && self.in_view(b)
                && (self.position.distance_squared(b.position) < (self.param.sep_radius).powi(2))
            //additional check, since separation should only be used for collision avoidance
            {
                let diff = self.position - b.position;
                let distance = self.position.distance(b.position);
                let distance = distance.max(1e-3);
                sum += diff.normalize_or_zero() / distance.powi(2); //force scales with distance: small distance -> large force, big distance -> almost no force.
                count += 1;
            }
        }
        if count == 0 {
            return vec3(0., 0., 0.);
        }
        (sum / (count as f32)).normalize_or_zero() * self.param.max_velocity
    }

    /// calculates the next velocity by combining cohesion, alignment, separation and optionally boundary forces with their respective weights, and applying acceleration based on mass and time_step.
    /// if the [BoundaryAction] is [BoundaryAction::Wrap], the position is set to the new position and there is no boundary force applied.
    pub fn calc_next_velocity<B: Boundary>(&mut self, boids: Vec<&Boid>, boundary: &B) -> Vec3 {
        //handle BoundaryAction depending on Boundary chosen
        let boundary_action = boundary.evaluate(self.get_boundary_context());
        let f_boundary = match boundary_action {
            BoundaryAction::Steering(steer) => steer,
            BoundaryAction::Wrap(new_pos) => {
                self.position = new_pos;
                vec3(0.0, 0.0, 0.0)
            }
        };

        //calculate all values and convert them to restricted force
        let cohesion = self.calc_desired_cohesion(&boids);
        let alignment = self.calc_desired_alignment(&boids);
        let separation = self.calc_desired_separation(&boids);

        let f_cohesion = self.calc_steering_force(cohesion);
        let f_alignment = self.calc_steering_force(alignment);
        let f_separation = self.calc_steering_force(separation);

        //combine all forces
        let f_comb = (self.param.cohesion_weight * f_cohesion)
            + (self.param.alignment_weight * f_alignment)
            + (self.param.separation_weight * f_separation)
            + (self.param.boundary_weight * f_boundary);

        //calculate and apply acceleration
        let acceleration = f_comb / self.param.mass;

        let v_new = self.current_velocity + acceleration * self.param.time_step;

        v_new.clamp_length_max(self.param.max_velocity)
    }

    /// main public function to update the boid. updates the given [Parameters] and calculates the next velocity and position. Runs a check with the [WarningHandler] for debug purpose
    pub fn update<B: Boundary>(&mut self, boids: Vec<&Boid>, param: Parameters, boundary: &B) {
        //update parameters to new setting
        self.param = param;
        //apply newly calculated velocity and throgh it the new position
        self.current_velocity = self.calc_next_velocity(boids, boundary);
        //optionally to make movement more naturally
        #[cfg(feature = "jitter")]
        {
            self.current_velocity += self.random_jitter(1.5);
        }
        self.position += self.current_velocity * self.param.time_step;

        //DEBUG tmp check if BOID is in boundary
        self.inside_boundary =
            self.handler
                .check(self.id, self.position, self.inside_boundary, boundary);
    }

    /// draws the boid as cube in the 3D space using [macroquad]'s [draw_cube] function.
    pub fn draw(&self, color: Color) {
        draw_cube(self.position, vec3(0.5, 0.5, 0.5), None, color);
    }
}
