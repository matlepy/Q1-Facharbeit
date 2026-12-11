use macroquad::time::get_frame_time;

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
    pub sep_radius: f32, //radius for separation, should be smaller than view_radius
    pub view_angle: f32, //half the view angle in radians, so PI -> 360 (since usually 2PI -> 360)
    pub max_velocity: f32,
    pub max_force: f32,
    pub mass: f32,
} // general Rule for these should be: separation > alignment ca. == cohesion

impl Default for Parameters {
    fn default() -> Self {
        Self {
            boid_count: 175.0,
            cohesion_weight: 1.,
            alignment_weight: 1.,
            separation_weight: 1.5,
            boundary_weight: 4.0,
            safe_margin: 12.0,
            time_step: get_frame_time(),
            view_radius: 70.0,
            sep_radius: 6.0,
            view_angle: std::f32::consts::PI * 0.43,
            max_velocity: 22.0,
            max_force: 55.0,
            mass: 2.5,
        }
    }
}
