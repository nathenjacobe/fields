use kiss3d::camera::ArcBall;
use kiss3d::light::Light;
use kiss3d::nalgebra as na;
use kiss3d::nalgebra::{Point2, Point3, Vector3};
use kiss3d::window::Window;

const K_E: f32 = 8.9875e9;
const VISUAL_SCALE: f32 = 1e-10;
const COULOMB_CONSTANT: f32 = K_E * VISUAL_SCALE;

const POTENTIAL_CLAMP: f32 = 3.0;
const GRID_SIZE: i32 = 50;
const GRID_HALF_SIZE: f32 = 10.0;
const GRID_STEP: f32 = (GRID_HALF_SIZE * 2.0) / GRID_SIZE as f32;

pub struct PointCharge {
    pub position: Point3<f32>,
    pub charge: f32,
}

pub struct Simulation {
    pub charges: Vec<PointCharge>,
}

impl Simulation {
    pub fn new() -> Self {
        Simulation {
            charges: Vec::new(),
        }
    }

    pub fn add_charge(&mut self, position_xz: Point2<f32>, charge: f32) {
        self.charges.push(PointCharge {
            position: Point3::new(position_xz.x, 0.0, position_xz.y),
            charge,
        });
    }

    pub fn add_charge_line(&mut self, start: Point2<f32>, end: Point2<f32>, num_charges: usize, total_charge: f32) {
        if num_charges == 0 {
            return;
        }

        let step = (end - start) / (num_charges as f32 - 1.0).max(1.0);
        let charge_per_point = total_charge / num_charges as f32;

        for i in 0..num_charges {
            let pos = start + step * i as f32;
            self.add_charge(pos, charge_per_point);
        }
    }

    fn calculate_potential_at(&self, x: f32, z: f32) -> f32 {
        let mut total_potential: f32 = 0.0;
        let p = Point3::new(x, 0.0, z);

        for charge in &self.charges {
            let r = na::distance(&charge.position, &p);

            if r < 1e-4 {continue;}
            total_potential += (COULOMB_CONSTANT * charge.charge) / r;
        }
        total_potential.clamp(-POTENTIAL_CLAMP, POTENTIAL_CLAMP)
    }

    fn calculate_field_at(&self, p: Point3<f32>) -> Vector3<f32> {
        let mut total_field = Vector3::zeros();

        for charge in &self.charges {
            let r_vec = p - charge.position;
            let r_mag_sq = r_vec.norm_squared();

            if r_mag_sq > 1e-4 {
                let r_hat = r_vec.normalize();
                total_field += (COULOMB_CONSTANT * charge.charge * r_hat) / r_mag_sq;
            }
        }
        total_field
    }

    fn draw_potential_surface(&self, window: &mut Window) {
        let mut heights: Vec<Vec<f32>> = vec![vec![0.0; (GRID_SIZE + 1) as usize]; (GRID_SIZE + 1) as usize];

        for i in 0..=GRID_SIZE {
            for j in 0..=GRID_SIZE {
                let x = (i as f32 * GRID_STEP) - GRID_HALF_SIZE;
                let z = (j as f32 * GRID_STEP) - GRID_HALF_SIZE;
                heights[i as usize][j as usize] = self.calculate_potential_at(x, z);
            }
        }

        for i in 0..=GRID_SIZE {
            for j in 0..=GRID_SIZE {
                let x = (i as f32 * GRID_STEP) - GRID_HALF_SIZE;
                let z = (j as f32 * GRID_STEP) - GRID_HALF_SIZE;
                let y = heights[i as usize][j as usize];
                let p = Point3::new(x, y, z);

                if i < GRID_SIZE {
                    let nx = ((i + 1) as f32 * GRID_STEP) - GRID_HALF_SIZE;
                    let ny = heights[(i + 1) as usize][j as usize];
                    let np = Point3::new(nx, ny, z);
                    let avg = (y + ny) * 0.5;
                    let color_val = (avg + POTENTIAL_CLAMP) / (2.0 * POTENTIAL_CLAMP);
                    let color = Point3::new(color_val, 0.2, 1.0 - color_val);
                    window.draw_line(&p, &np, &color);
                }

                if j < GRID_SIZE {
                    let nz = ((j + 1) as f32 * GRID_STEP) - GRID_HALF_SIZE;
                    let ny = heights[i as usize][(j + 1) as usize];
                    let np = Point3::new(x, ny, nz);
                    let avg = (y + ny) * 0.5;
                    let color_val = (avg + POTENTIAL_CLAMP) / (2.0 * POTENTIAL_CLAMP);
                    let color = Point3::new(color_val, 0.2, 1.0 - color_val);
                    window.draw_line(&p, &np, &color);
                }
            }
        }
    }

    fn draw_field_lines(&self, window: &mut Window) {
        let line_steps = 150;
        let step_size = 0.2;
        let arrow_size = 0.18;
        let arrow_angle = std::f32::consts::FRAC_PI_6;
        
        let line_color = Point3::new(0.0, 0.5, 0.0);

        for charge in &self.charges {
            if charge.charge < 0.0 {continue}
            let num_lines = (charge.charge.abs() * 8.0).min(40.0) as i32;
            
            for i in 0..num_lines {
                let angle = 2.0 * std::f32::consts::PI * (i as f32) / (num_lines as f32);
                let mut tracer = charge.position + Vector3::new(angle.cos() * 0.2, 0.0, angle.sin() * 0.2);

                for step in 0..line_steps {
                    let field = self.calculate_field_at(tracer);
                    if field.norm() < 1e-6 { break; }

                    let direction = field.normalize();
                    let next_point = tracer + direction * step_size;

                    window.draw_line(&tracer, &next_point, &line_color);

                    if step % 10 == 0 && step > 0 {
                        let rot_plus = na::Rotation3::from_axis_angle(&na::Vector3::y_axis(), arrow_angle);
                        let rot_minus = na::Rotation3::from_axis_angle(&na::Vector3::y_axis(), -arrow_angle);
                        let head_dir1 = rot_plus * direction;
                        let head_dir2 = rot_minus * direction;
                        let p1 = next_point - head_dir1.normalize() * arrow_size;
                        let p2 = next_point - head_dir2.normalize() * arrow_size;
                        window.draw_line(&next_point, &p1, &line_color);
                        window.draw_line(&next_point, &p2, &line_color);
                    }

                    tracer = next_point;

                    if tracer.x.abs() > GRID_HALF_SIZE || tracer.z.abs() > GRID_HALF_SIZE { break; }

                    let near_negative = self.charges.iter().any(|other_charge|
                        other_charge.charge < 0.0 && na::distance(&tracer, &other_charge.position) < 0.3
                    );
                    if near_negative { break; }
                }
            }
        }
        
    }
}

fn main() {
    let mut window = Window::new("e fields");
    window.set_light(Light::StickToCamera);

    let eye = Point3::new(0.0, 20.0, 10.0);
    let at = Point3::origin();
    let mut camera = ArcBall::new(eye, at);



    let mut simulation = Simulation::new();
    
    simulation.add_charge(Point2::new(-5.0, -5.0), 5.0);
    simulation.add_charge(Point2::new(5.0, 5.0), -5.0);
    // simulation.add_charge(Point2::new(0.0, 0.0), -5.0);
    // simulation.add_charge_line(Point2::new(-5.0, -5.0), Point2::new(0.0, 5.0), 10, 5.0);
    // simulation.add_charge_line(Point2::new(5.0, -5.0), Point2::new(10.0, 5.0), 10, -5.0);

    while window.render_with_camera(&mut camera) {
        for charge in &simulation.charges {
            let color = if charge.charge > 0.0 {
                Point3::new(1.0, 0.0, 0.0)
            } else {
                Point3::new(0.0, 0.0, 1.0)
            };
            let p = &charge.position;
            let offset = 0.35;

            // draw little 3d + signs so its easier to see the charges.
            window.draw_line(&Point3::new(p.x - offset, p.y, p.z), &Point3::new(p.x + offset, p.y, p.z), &color);
            window.draw_line(&Point3::new(p.x, p.y - offset, p.z), &Point3::new(p.x, p.y + offset, p.z), &color);
            window.draw_line(&Point3::new(p.x, p.y, p.z - offset), &Point3::new(p.x, p.y, p.z + offset), &color);
        }

        simulation.draw_potential_surface(&mut window);

        simulation.draw_field_lines(&mut window);
    }
}
