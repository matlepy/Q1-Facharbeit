#[derive(Copy, Clone)]
pub struct Parameters {
    //should be simple and selfexplanatory
    pub boid_count: f32,
    pub cohesion_weight: f32,
    pub alignment_weight: f32,
    pub separation_weight: f32,
    pub boundary_weight: f32,
    pub safe_margin: f32,
    pub time_step: f32,
    pub view_radius: f32,
    pub view_angle: f32, 
    pub max_velocity: f32,
    pub max_force: f32, 
    pub mass: f32,      
} // general Rule for these should be: separation > alignment ca. == cohesion
