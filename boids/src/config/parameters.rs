#[derive(Copy, Clone)]
pub struct Parameters {
    pub boid_count: f32,
    pub cohesion_weight: f32,
    pub alignment_weight: f32,
    pub separation_weight: f32,
    pub boundary_weight: f32,
    pub safe_margin: f32,
    pub time_step: f32,
    pub view_radius: f32,
    pub view_angle: f32, //limiting angle a boid can see other boids
    pub max_velocity: f32,
    pub max_force: f32, //Maximum Force the boid can experience, above will be capped
    pub mass: f32,      //Mass of the boid in kg for acceleration
} // general Rule for these should be: separation > alignment ca. == cohesion
