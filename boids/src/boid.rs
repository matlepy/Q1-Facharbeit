//! The [`Boid`] type and the three steering rules.
//!
//! A boid stores its position and velocity. [`Boid::update`] calculates the
//! next velocity from cohesion, alignment and separation.

use crate::boundary::*;
use crate::parameters::Parameters;
use crate::warning_handler::WarningHandler;

use macroquad::prelude::*;

/// One simulated boid.
///
/// The fields are public so the simulation can read and update them.
#[derive(Clone)]
pub struct Boid<'a> {
    /// Unique id inside the simulation.
    pub id: u16,
    /// Current position in 3D space.
    pub position: Vec3,
    /// Current velocity (direction and speed).
    current_velocity: Vec3,
    /// Parameters used by this boid.
    parameter: Parameters,
    /// `true` if the boid is inside the boundary. Used for debug output.
    pub inside_boundary: bool,
    /// Handler for boundary warnings. Used for debug output.
    handler: &'a WarningHandler,
}
#[cfg(all(feature = "direction-based", feature = "vector-based"))]
compile_error!("Features 'direction-based' and 'vector-based' are not compatible. Choose one!");

#[cfg(not(any(feature = "direction-based", feature = "vector-based")))]
compile_error!("There needs to be one Feature of 'direction-based' or 'vector-based' active!");
impl<'a> Boid<'a> {
    /// Creates a new boid.
    ///
    /// `inside_boundary` is set to `true`, because the starting position is
    /// assumed to be inside the boundary.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// use boids::boid::Boid;
    /// use boids::config::parameters::Parameters;
    /// use boids::debug_tools::warning_handler::WarningHandler;
    /// use macroquad::prelude::vec3;
    ///
    /// let handler = WarningHandler::new(false);
    /// let _boid = Boid::new(
    ///     vec3(0.0, 0.0, 0.0),
    ///     vec3(1.0, 0.0, 0.0),
    ///     Parameters::default(),
    ///     &handler,
    ///     0,
    /// );
    /// ```
    pub fn new(
        starting_pos: Vec3,
        starting_vel: Vec3,
        parameter: Parameters,
        warning_handler: &'a WarningHandler,
        id: u16,
    ) -> Self {
        Boid {
            id,
            position: starting_pos,
            current_velocity: starting_vel,
            parameter,
            inside_boundary: true, //assuming starting position is inside boundary
            handler: warning_handler,
        }
    }

    /// Creates a random vector in the range `-max_jitter..max_jitter`.
    ///
    /// The jitter adds a small random movement to the boid.
    #[cfg(feature = "jitter")]
    fn random_jitter(&self, max_jitter: f32) -> Vec3 {
        let jitter_x = real_rand::random_range(-max_jitter..max_jitter);
        let jitter_y = real_rand::random_range(-max_jitter..max_jitter);
        let jitter_z = real_rand::random_range(-max_jitter..max_jitter);
        vec3(jitter_x, jitter_y, jitter_z)
    }

    /// Converts a desired velocity into a steering force.
    ///
    /// The force is the difference between the desired and the current
    /// velocity, capped at `max_force`.
    fn steering_force(&self, desired: Vec3) -> Vec3 {
        if desired.length_squared() < 1e-12 {
            return vec3(0., 0., 0.);
        }
        (desired - self.current_velocity).clamp_length_max(self.parameter.max_force)
    }

    /// Returns `true` if another boid is inside the view angle.
    ///
    /// The angle is measured between the current velocity and the direction
    /// to the other boid.
    fn in_view(&self, b: &Boid) -> bool {
        let diff = b.position - self.position;
        if self.current_velocity.length_squared() < 1e-12 || diff.length_squared() < 1e-12 {
            return true;
        }
        let alpha = self.current_velocity.angle_between(diff);
        alpha < self.parameter.view_angle
    }

    /// Returns a [`BoundaryContext`] with the data for the boundary check.
    fn get_boundary_context(&self) -> BoundaryContext {
        BoundaryContext {
            position: self.position,
            velocity: self.current_velocity,
            safe_margin: self.parameter.safe_margin,
            max_velocity: self.parameter.max_velocity,
            max_force: self.parameter.max_force,
        }
    }

    //main functions for calculating desired velocity for each of the three rules of boids: cohesion, alignment and separation.
    /// Calculates the desired velocity for cohesion.
    ///
    /// The boid moves towards the center of all boids in view. The result is
    /// scaled by `max_velocity`.
    fn center_of(&self, boids: &Vec<&Boid>) -> Vec3 {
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

        center
    }
    /// Calculates the desired velocity for alignment.
    ///
    /// The boid moves in the average direction of all boids in view. The
    /// result is scaled by `max_velocity`.
    fn avg_velocity(&self, boids: &Vec<&Boid>) -> Vec3 {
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

        avg_velocity
    }
    /// Calculates the desired velocity for separation.
    ///
    /// The boid moves away from boids inside `sep_radius`. The result is
    /// scaled by `max_velocity`.
    fn avg_separation(&self, boids: &Vec<&Boid>) -> Vec3 {
        //calculating the avg of vectors pointiung away from other boids scaling with distance
        let mut count = 0;
        let mut sum: Vec3 = vec3(0.0, 0.0, 0.0);
        for b in boids {
            // Additional check, since separation should only be used for collision avoidance
            if b.id != self.id
                // && self.in_view(b) If used, the boid can not prevent collisions from behind.
                && (self.position.distance_squared(b.position) < (self.parameter.sep_radius).powi(2))
            {
                let diff = self.position - b.position;
                let distance = self.position.distance(b.position);
                let distance = distance.max(1e-3);
                sum += diff / distance.powi(2); // Force scales with distance: small distance -> large force, big distance -> almost no force.
                count += 1;
            }
        }
        if count == 0 {
            return vec3(0., 0., 0.);
        }
        let avg_avoidance = sum / count as f32;

        avg_avoidance
    }

    /// Calculates the next velocity of the boid.
    ///
    /// The method combines cohesion, alignment, separation and the boundary
    /// force with their weights. If the boundary returns
    /// [`BoundaryAction::Wrap`], the position is updated and no boundary force
    /// is added.
    fn next_velocity<B: Boundary>(&mut self, boids: Vec<&Boid>, boundary: &B) -> Vec3 {
        //handle BoundaryAction depending on Boundary chosen
        let boundary_action = boundary.evaluate(self.get_boundary_context());
        let desired_boundary = match boundary_action {
            BoundaryAction::Steering(steer) => steer,
            BoundaryAction::Wrap(new_pos) => {
                self.position = new_pos;
                vec3(0.0, 0.0, 0.0)
            }
        };

        let mut f_comb: Vec3 = vec3(0., 0., 0.); //can never be read without value due to set compile errors in main.rs
        #[cfg(feature = "direction-based")]
        {
            let cohesion = (self.center_of(&boids) - self.position).normalize_or_zero()
                * self.parameter.max_velocity;
            let alignment =
                self.avg_velocity(&boids).normalize_or_zero() * self.parameter.max_velocity;
            let separation =
                self.avg_separation(&boids).normalize_or_zero() * self.parameter.max_velocity;

            let f_cohesion = self.steering_force(cohesion);
            let f_alignment = self.steering_force(alignment);
            let f_separation = self.steering_force(separation);
            let f_boundary = self.steering_force(desired_boundary);

            //combine all forces
            f_comb = (self.parameter.cohesion_weight * f_cohesion)
                + (self.parameter.alignment_weight * f_alignment)
                + (self.parameter.separation_weight * f_separation)
                + (self.parameter.boundary_weight * f_boundary);

            f_comb = f_comb.clamp_length_max(self.parameter.max_force);
        }
        #[cfg(feature = "vector-based")]
        {
            let cohesion = (self.center_of(&boids) - self.position)
                .clamp_length_max(self.parameter.max_velocity);

            let alignment = self
                .avg_velocity(&boids)
                .clamp_length_max(self.parameter.max_velocity);

            let separation = self
                .avg_separation(&boids)
                .clamp_length_max(self.parameter.max_velocity);

            let v_comb: Vec3 = (cohesion * self.parameter.cohesion_weight
                + alignment * self.parameter.alignment_weight
                + separation * self.parameter.separation_weight
                + desired_boundary.clamp_length_max(self.parameter.max_velocity)
                    * self.parameter.boundary_weight)
                .clamp_length_max(self.parameter.max_velocity);
            f_comb = self.steering_force(v_comb);
        }

        //calculate and apply acceleration
        let acceleration: Vec3 = f_comb / self.parameter.mass;

        let v_new: Vec3 = self.current_velocity + acceleration * self.parameter.time_step;

        v_new.clamp_length_max(self.parameter.max_velocity)
    }

    /// Updates the boid for one simulation step.
    ///
    /// The method stores the new parameters, calculates the next velocity,
    /// moves the boid and checks the boundary.
    pub fn update<B: Boundary>(&mut self, boids: Vec<&Boid>, parameter: Parameters, boundary: &B) {
        // Update parameters to new setting
        self.parameter = parameter;
        // Apply newly calculated velocity
        self.current_velocity = self.next_velocity(boids, boundary);

        // Optional random movement for more natural behaviour
        #[cfg(feature = "jitter")]
        {
            self.current_velocity += self.random_jitter(1.5);
        }
        self.position += self.current_velocity * self.parameter.time_step;

        // DEBUG check if Boid is in Boundary
        self.inside_boundary =
            self.handler
                .check(self.id, self.position, self.inside_boundary, boundary);
    }

    /// Draws the boid as a small cube in 3D space.
    pub fn draw(&self, color: Color) {
        draw_cube(self.position, vec3(0.5, 0.5, 0.5), None, color);
    }
}
