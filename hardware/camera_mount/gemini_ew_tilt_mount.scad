// Adjustable tilt mount for the Orbbec Gemini EW (PLA, FDM).
//
//  cradle : U-shaped holder; camera fixed with M3 screws through slots (rear 2x M3 and/or bottom 1x M3),
//           so the unconfirmed hole positions of the EW do not matter. Both ends open (USB-C + cable).
//  fork   : two arms + base plate. Cradle pivots on an M5 bolt along the camera's long axis; loosen the
//           wing nut, set the tilt, tighten. Ticks every 15 deg on the cradle ears, pointer on the arm.
//  base   : two slots for M5/M6 (aluminium profile T-nuts, wall, cabinet frame).
//
// Camera size from the Orbbec Gemini E datasheet v1.1: 89.82 x 25.10 x 25.10 mm, bottom M3 (5.5 mm deep),
// rear 2x M3. MEASURE YOUR EW and adjust cam_* below before printing.
//
// Render one part:  openscad -D 'part="cradle"' -o cradle.stl gemini_ew_tilt_mount.scad
//                   openscad -D 'part="fork"'   -o fork.stl   gemini_ew_tilt_mount.scad
// Print: PLA, 0.2 mm layers, 4 walls, 30-40 % infill, no supports.
//        Cradle: lying on its BACK wall (flat outer face on the bed). Fork: base plate down.
// Hardware: 1x M5x60 bolt + M5 washer + M5 wing nut (or nyloc), 2-3x M3x8 screws + washers.

part = "assembly";          // "cradle" | "fork" | "assembly"
tilt = 35;                  // assembly preview only: camera tilt [deg], positive = looking down

/* [Camera] */
cam_len   = 89.82;
cam_h     = 25.10;          // height (front view)
cam_d     = 25.10;          // depth (front to back)
clear     = 0.4;            // fit clearance for PLA

/* [Cradle] */
wall      = 3.0;            // back wall thickness
floor_t   = 4.0;            // floor thickness
floor_len = 84;             // shorter than the camera: both ends stay free for USB-C and cable
lip_h     = 3.0;            // front lip height (must stay below the lenses, ~6.6 mm above the bottom)
back_h    = 20;             // back wall height
rear_slot_z   = cam_h / 2;  // rear M3 holes: vertically centred (datasheet rear view)
rear_slot_x   = [10, 36];   // slot span from centre, covers a hole spacing of ~20..72 mm
bottom_slot_x = [-10, 20];  // bottom M3 slot span (hole slightly off centre in the datasheet drawing)
m3        = 3.4;

/* [Pivot] */
pivot_to_floor = 10;        // pivot axis below the cradle floor (keeps the fork clear of the camera)
ear_t     = 4.0;            // ear thickness (x)
ear_r     = 18;             // ear disc radius around the pivot
m5        = 5.5;
arm_t     = 5.0;
arm_gap   = 0.5;            // ear-to-arm gap
arm_top_r = 10;
arm_len   = 32;             // pivot to top of base plate

/* [Base] */
base_t    = 5;
base_w    = 40;             // y
slot_w    = 6.5;            // fits M5 and M6
slot_len  = 18;
slot_x    = 22;

$fn = 64;

inner_d = cam_d + 2 * clear;
ear_x   = floor_len / 2;                       // ears sit at the floor ends
arm_x   = ear_x + arm_gap;                     // inner face of each arm
fork_len = 2 * (arm_x + arm_t);

module slot(len, w, h) {                       // slot along x, centred at origin, through z
    hull() for (s = [-1, 1]) translate([s * (len - w) / 2, 0, 0]) cylinder(d = w, h = h, center = true);
}

module ticks(r_in, r_out) {                    // 15-degree ticks, long ones at 0 / +-45 / +-90
    for (a = [-90 : 15 : 90]) rotate([a, 0, 0])
        translate([0, -0.4, r_in]) cube([0.8, 0.8, (a % 45 == 0 ? r_out : r_out - 2) - r_in]);
}

module cradle() {
    z0 = pivot_to_floor;                       // floor bottom (pivot at origin)
    difference() {
        union() {
            // floor
            translate([-floor_len / 2, -inner_d / 2, z0]) cube([floor_len, inner_d + wall, floor_t]);
            // back wall (+y = camera back)
            translate([-floor_len / 2, inner_d / 2, z0]) cube([floor_len, wall, floor_t + back_h]);
            // front lip
            translate([-floor_len / 2, -inner_d / 2 - wall, z0]) cube([floor_len, wall, floor_t + lip_h]);
            // ears: disc around the pivot + web up to the floor, trimmed flush with the back face
            // so the cradle prints lying on its back wall without supports
            intersection() {
                for (s = [-1, 1]) translate([s > 0 ? ear_x - ear_t : -ear_x, 0, 0]) rotate([0, 90, 0])
                    linear_extrude(ear_t) hull() {
                        circle(r = ear_r);
                        translate([-(z0 + floor_t), -inner_d / 2 - wall]) square([0.01, inner_d + 2 * wall]);
                    }
                translate([-floor_len, -100, -100]) cube([2 * floor_len, 100 + inner_d / 2 + wall, 200]);
            }
        }
        // pivot bore
        rotate([0, 90, 0]) cylinder(d = m5, h = floor_len + 10, center = true);
        // bottom M3 slot
        translate([(bottom_slot_x[0] + bottom_slot_x[1]) / 2, 0, z0 + floor_t / 2])
            slot(bottom_slot_x[1] - bottom_slot_x[0], m3, floor_t + 2);
        // rear M3 slots
        for (s = [-1, 1]) translate([s * (rear_slot_x[0] + rear_slot_x[1]) / 2, inner_d / 2 + wall / 2,
                                     z0 + floor_t + rear_slot_z])
            rotate([90, 0, 0]) slot(rear_slot_x[1] - rear_slot_x[0], m3, wall + 2);
        // angle ticks engraved on the outer ear faces
        for (s = [-1, 1]) translate([s > 0 ? ear_x - 0.6 : -ear_x - 0.2, 0, 0]) ticks(arm_top_r + 1.5, ear_r - 0.8);
    }
}

module fork() {
    difference() {
        union() {
            for (s = [-1, 1]) translate([s > 0 ? arm_x : -arm_x - arm_t, 0, 0]) rotate([0, 90, 0])
                linear_extrude(arm_t) hull() {
                    circle(r = arm_top_r);
                    translate([arm_len - 0.01, -base_w / 2 + 4]) square([0.01, base_w - 8]);
                }
            translate([-fork_len / 2, -base_w / 2, -arm_len - base_t]) cube([fork_len, base_w, base_t]);
        }
        rotate([0, 90, 0]) cylinder(d = m5, h = fork_len + 10, center = true);
        // pointer: groove from the bore to the top of each arm (outer face)
        for (s = [-1, 1]) translate([s * (arm_x + arm_t) - 0.6, -0.5, m5 / 2 + 0.5])
            cube([1.2, 1.0, arm_top_r]);
        for (s = [-1, 1]) translate([s * slot_x, 0, -arm_len - base_t / 2]) rotate([0, 0, 90])
            slot(slot_len, slot_w, base_t + 2);
    }
}

module camera_ghost() {
    color([0.15, 0.15, 0.17, 0.6])
    translate([0, 0, pivot_to_floor + floor_t + cam_h / 2])
        hull() for (s = [-1, 1]) translate([s * (cam_len - cam_h) / 2, 0, 0])
            rotate([90, 0, 0]) cylinder(d = cam_h, h = cam_d, center = true);
}

if (part == "cradle") cradle();
else if (part == "fork") fork();
else {
    color("orange") fork();
    rotate([tilt, 0, 0]) { color("lightgrey") cradle(); camera_ghost(); }
}
