// Ceiling mount for an Arducam B0495 (AR0234 global-shutter USB 3.0) camera,
// looking straight down at the practice field. Team 1069A ground-truth rig.
//
// Two printed parts (PETG, no supports):
//   part = "ceiling" : plate that screws into a joist + two side walls (print plate-down)
//   part = "face"    : face plate the camera bolts to; screws onto the wall ends (print flat)
//   part = "assembly": preview with a ghost camera, ceiling and open-door envelope
//
// Coordinates: z = 0 is the ceiling, z is negative going down. x runs along the joist.
// The cable exits through the two open sides (+y / -y).
//
// Dimensions in mm. Camera numbers are from the B0495 datasheet drawing (board 34 x 34,
// M2 holes on a 28 mm square, 20.2 mm from the front plate to the back of the USB-C
// socket). CHECK THEM WITH CALIPERS when the camera arrives, especially if the enclosure
// version adds a back cover.
//
// Render STLs:  openscad -D 'part="ceiling"' -o ceiling.stl ceiling_camera_mount.scad
//               openscad -D 'part="face"'    -o face.stl    ceiling_camera_mount.scad

/* [Part] */
part = "assembly"; // [assembly, ceiling, face]

/* [Garage clearance] */
// Gap between the ceiling and the top of the open garage door (6 in)
door_gap = 152.4;
// Clearance to keep between the lowest point of camera+mount and the open door (2.5 in)
door_margin = 63.5;

/* [Camera (B0495 datasheet; verify with calipers)] */
// Camera board width (square)
cam_board = 34;
// Mounting hole pitch (square pattern)
cam_hole_pitch = 28;
// Mounting hole clearance diameter (M2)
cam_hole_d = 2.4;
// Front plate face to back of the USB-C socket
cam_stack_depth = 20.2;
// Extra depth if the enclosure's back cover sits behind the board stack
cam_back_cover = 4;
// Height of the right-angle USB-C plug above the socket (measure the cable)
plug_height = 14;
// Lens length below the camera front plate (stock lens: 20)
lens_length = 20;
// Clear opening for the lens holder (corners keep the M2 holes)
lens_opening_d = 26;

/* [Ceiling plate] */
// Length along the joist
plate_len = 110;
// Width across the joist (joist is 38 mm wide; plate may overhang)
plate_w = 60;
plate_t = 5;
// Distance of each screw slot from the centre (along the joist)
slot_radius = 40;
// Rotation range of the arc slots (+/- degrees) for lining up with the field
slot_sweep = 12;
// Slot width (#8 wood screw shank ~4.2)
slot_w = 4.6;

/* [Cage] */
wall_t = 8;
// Gap between the camera board and each wall
board_clear = 1;
// Air gap above the plug
plug_clear = 2;
face_t = 4;
// Face plate overhang beyond the walls (keeps the M3 head counterbores inside)
face_margin = 2;
// Face plate depth along y (open-side direction)
face_depth = 44;
// Wall-to-face-plate screws (M3 self-tapping or M3 into heat-set inserts)
m3_clear_d = 3.4;
m3_pilot_d = 2.5;
m3_pilot_depth = 12;
m3_head_d = 6.2;
m3_head_depth = 2.5;
// y position of the two screws in each wall
m3_y = 16;
// M2 camera screw head counterbore (from the bottom of the face plate)
m2_head_d = 4.2;
m2_head_depth = 1.6;

/* [Preview] */
// Show the ceiling and open-door planes in the assembly preview
show_envelope = true;

/* [Cable tie anchors] */
tie_anchor = true;
tie_slot_w = 5;
tie_slot_h = 2.2;

$fn = 64;

// ---- derived ----
cage_inner_x = cam_board + 2 * board_clear;            // between the walls
cage_outer_x = cage_inner_x + 2 * wall_t;
cage_inner_h = cam_stack_depth + cam_back_cover + plug_height + plug_clear;
wall_x = cage_inner_x / 2 + wall_t / 2;                // wall centreline
face_top_z = -(plate_t + cage_inner_h);                // top of the face plate
face_bot_z = face_top_z - face_t;
lens_bottom_z = face_top_z - lens_length;              // camera front plate rests on the face plate
total_drop = -min(face_bot_z, lens_bottom_z);
max_drop = door_gap - door_margin;

echo(str("Cage inner height  ", cage_inner_h, " mm"));
echo(str("Total drop below ceiling  ", total_drop, " mm  (", total_drop / 25.4, " in)"));
echo(str("Allowed drop  ", max_drop, " mm  (", max_drop / 25.4, " in)"));
echo(str("Clearance to open door  ", door_gap - total_drop, " mm  (", (door_gap - total_drop) / 25.4, " in)"));
assert(total_drop <= max_drop, "Camera + mount hangs too low for the open garage door");
assert(lens_opening_d / 2 < cam_hole_pitch / 2 * sqrt(2) - cam_hole_d, "Lens opening cuts into the M2 holes");
assert(m3_y + m3_head_d / 2 < face_depth / 2, "M3 screws too close to the face plate edge");
assert(wall_x + m3_head_d / 2 < cage_outer_x / 2 + face_margin - 1, "M3 head counterbore breaks out of the face plate side");
assert(m3_pilot_d / 2 + 1.5 <= wall_t / 2, "Wall too thin around the M3 pilot hole");

// ---- parts ----

module arc_slot(r, sweep, w, h) {
    // Slot along an arc of radius r about the origin, centred on the +x axis.
    // A true arc (a straight slot would bind: the chord sags ~0.9 mm at r = 40, +/-12 deg).
    step = 2;
    for (a = [-sweep : step : sweep - step])
        hull() for (b = [a, a + step]) rotate(b) translate([r, 0, 0]) cylinder(d = w, h = h);
}

module ceiling_part() {
    difference() {
        union() {
            // plate: z from 0 down to -plate_t
            translate([-plate_len / 2, -plate_w / 2, -plate_t]) cube([plate_len, plate_w, plate_t]);
            // walls
            for (s = [-1, 1])
                translate([s * wall_x - wall_t / 2, -face_depth / 2, face_top_z])
                    cube([wall_t, face_depth, cage_inner_h + 0.01]);
            // cable tie anchors just outside each open side
            if (tie_anchor) for (s = [-1, 1])
                translate([-6, s * (face_depth / 2 + 4) - 3, -plate_t - 6]) cube([12, 6, 6.01]);
        }
        // screw slots (both ends, mirrored)
        for (m = [0, 1]) mirror([m, 0, 0])
            translate([0, 0, -plate_t - 1]) arc_slot(slot_radius, slot_sweep, slot_w, plate_t + 2);
        // pilot holes in the wall ends for the face plate screws
        for (s = [-1, 1], t = [-1, 1])
            translate([s * wall_x, t * m3_y, face_top_z - 1]) cylinder(d = m3_pilot_d, h = m3_pilot_depth + 1);
        // tie tunnels (along x, through each anchor block)
        if (tie_anchor) for (s = [-1, 1])
            translate([-7, s * (face_depth / 2 + 4) - tie_slot_w / 2, -plate_t - 2 - tie_slot_h])
                cube([14, tie_slot_w, tie_slot_h]);
    }
}

module face_part() {
    difference() {
        translate([-cage_outer_x / 2 - face_margin, -face_depth / 2, face_bot_z]) cube([cage_outer_x + 2 * face_margin, face_depth, face_t]);
        // lens opening
        translate([0, 0, face_bot_z - 1]) cylinder(d = lens_opening_d, h = face_t + 2);
        // camera M2 holes + head counterbores from below
        for (sx = [-1, 1], sy = [-1, 1]) translate([sx * cam_hole_pitch / 2, sy * cam_hole_pitch / 2, 0]) {
            translate([0, 0, face_bot_z - 1]) cylinder(d = cam_hole_d, h = face_t + 2);
            translate([0, 0, face_bot_z - 1]) cylinder(d = m2_head_d, h = m2_head_depth + 1);
        }
        // M3 holes to the walls + head counterbores from below
        for (sx = [-1, 1], sy = [-1, 1]) translate([sx * wall_x, sy * m3_y, 0]) {
            translate([0, 0, face_bot_z - 1]) cylinder(d = m3_clear_d, h = face_t + 2);
            translate([0, 0, face_bot_z - 1]) cylinder(d = m3_head_d, h = m3_head_depth + 1);
        }
    }
}

module ghost_camera() {
    // board stack (+ back cover) sitting on the face plate, face down
    color("dimgray", 0.6) translate([-cam_board / 2, -cam_board / 2, face_top_z])
        cube([cam_board, cam_board, cam_stack_depth + cam_back_cover]);
    // right-angle plug on the back
    color("orange", 0.6) translate([-6, -12, face_top_z + cam_stack_depth + cam_back_cover])
        cube([12, 30, plug_height]);
    // lens
    color("black", 0.7) translate([0, 0, lens_bottom_z]) cylinder(d = 14, h = lens_length);
}

if (part == "ceiling") {
    // print orientation: plate on the bed
    rotate([180, 0, 0]) ceiling_part();
} else if (part == "face") {
    translate([0, 0, -face_bot_z]) face_part();
} else {
    color("#0090c8") ceiling_part();
    color("#8b45f0") face_part();
    ghost_camera();
    // ceiling (thin slab) and the open-door envelope, for scale
    if (show_envelope) {
    color("white", 0.15) translate([-90, -60, 0]) cube([180, 120, 2]);
    color("red", 0.12) translate([-90, -60, -door_gap - 3]) cube([180, 120, 3]);
    }
}
