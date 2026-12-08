// nano-ai-drone: Parametric 5" Deadcat Unibody Carbon Frame (4.0mm 3K CF)
// - 225mm diagonal wheelbase
// - 12 deg front arm sweep (keeps 5" props outside Global Shutter camera FOV)
// - Native 58x49mm Raspberry Pi 5 mounting + dual 30.5x30.5mm / 20x20mm FC stack

$fn = 48;

plate_thickness = 4.0;
wheelbase = 225.0;
arm_radius = wheelbase / 2.0;
front_sweep_deg = 12.0;
rear_angle_deg = 42.0;
arm_width = 13.5;

// Motor mount (16x16mm M3 for 2004/2205 motors)
motor_bolt_circle = 16.0;
motor_bolt_d = 3.1;
motor_shaft_d = 6.5;

// Stack & Pi 5 mounting
pi5_dx = 58.0;
pi5_dy = 49.0;
pi5_hole_d = 2.7; // M2.5

fc_305 = 30.5;
fc_305_d = 3.1;   // M3
fc_20 = 20.0;
fc_20_d = 2.1;    // M2

module arm_2d(angle_deg, length, width) {
    rotate([0, 0, angle_deg])
    hull() {
        circle(d = width);
        translate([length, 0]) circle(d = width + 6.0);
    }
}

module motor_holes_2d(angle_deg, length) {
    rotate([0, 0, angle_deg])
    translate([length, 0]) {
        circle(d = motor_shaft_d);
        for (a = [45, 135, 225, 315]) {
            rotate([0, 0, a])
            translate([motor_bolt_circle / 2.0, 0])
            circle(d = motor_bolt_d);
        }
    }
}

module rect_holes_2d(dx, dy, hole_d) {
    for (sx = [-1, 1], sy = [-1, 1]) {
        translate([sx * dx / 2.0, sy * dy / 2.0])
        circle(d = hole_d);
    }
}

module frame_2d() {
    front_angle = 45.0 - front_sweep_deg; // Swept outward/back for clear front FOV
    rear_angle = 180.0 - rear_angle_deg;

    difference() {
        union() {
            // Central fuselage plate (supports Pi 5 + FC stack + USB-C hub)
            hull() {
                translate([-42, -28]) circle(r = 8);
                translate([ 42, -28]) circle(r = 8);
                translate([-42,  28]) circle(r = 8);
                translate([ 42,  28]) circle(r = 8);
            }
            // 4 Deadcat arms (+X is forward)
            arm_2d( front_angle, arm_radius, arm_width);
            arm_2d(-front_angle, arm_radius, arm_width);
            arm_2d( rear_angle,  arm_radius, arm_width);
            arm_2d(-rear_angle,  arm_radius, arm_width);
        }

        // Motor mounting holes
        motor_holes_2d( front_angle, arm_radius);
        motor_holes_2d(-front_angle, arm_radius);
        motor_holes_2d( rear_angle,  arm_radius);
        motor_holes_2d(-rear_angle,  arm_radius);

        // Raspberry Pi 5 mounting (58x49mm M2.5)
        rect_holes_2d(pi5_dx, pi5_dy, pi5_hole_d);

        // Dual FC stack mounting (30.5x30.5mm M3 & 20x20mm M2)
        rect_holes_2d(fc_305, fc_305, fc_305_d);
        rect_holes_2d(fc_20,  fc_20,  fc_20_d);

        // Weight-reduction & USB-C cable routing slots
        translate([ 22, 0]) hull() { translate([0, -8]) circle(d = 6); translate([0, 8]) circle(d = 6); }
        translate([-22, 0]) hull() { translate([0, -8]) circle(d = 6); translate([0, 8]) circle(d = 6); }
    }
}

// Render 3D 4.0mm plate (use projection() for 2D DXF CNC export)
linear_extrude(height = plate_thickness)
    frame_2d();