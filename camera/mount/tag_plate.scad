// AprilTag plates for the overhead camera, printed in two colours on an AMS.
// Team 1069A ground-truth rig. Generated per tag by camera/tag_plates.py, which passes
// the tag's black squares (`rects`) and checks the result decodes; render by hand only
// for a preview.
//
// Print FACE DOWN on the textured PEI plate (a matte face, no layer lines): z = 0 is the
// tag face, the plate builds up from it. The black squares are inlaid `inlay` mm into a
// white body, so the AMS only swaps colour in the first few layers. The pattern is
// mirrored in x so it reads correctly once the print is turned over (tag_plates.py
// decodes it as seen from the face).
//
//   kind = "floor": survey board laid on a tile-seam crossing. Notches at the middle of
//                   each edge line up with the seams; the arrow points to the planner's
//                   top wall; the id is under the tag.
//   kind = "robot": overhanging plate that bolts to a vertical VEX C-channel through a
//                   flange hanging down from one edge (no supports: the flange and ribs
//                   build upward from the plate's back).
//   part = "white" / "black" / "preview"
//
// In Bambu Studio: import both STLs of a tag together, answer "load as a single object
// with multiple parts", give the black part black PLA and the body white PLA (matte
// filament if you have it: less glare under work lights).

/* [Part] */
kind = "floor";     // [floor, robot]
part = "preview";   // [preview, white, black]
// Tag id shown on the plate
label = "10";
// Black squares as [x0, y0, x1, y1] in mm, tag centred on the origin, ALREADY mirrored
// for face-down printing (tag_plates.py fills this in; the default is a plain square)
rects = [[-63.5, -63.5, 63.5, 63.5]];

/* [Tag] */
// Side of the black square of the tag, mm (5 in)
tag_size = 127.0;
// Depth of the black inlay, mm (3 layers at 0.2 mm; 0.6 mm of black PLA is opaque)
inlay = 0.6;

/* [Floor plate] */
// Plate side, mm (the printed page's cut line is 7 in = 177.8 mm)
floor_size = 180;
// Plate thickness, mm (measure the print: it goes in floor_tags.height_in)
floor_t = 3.0;
// Seam notch depth and width, mm
notch_depth = 4;
notch_width = 8;

/* [Robot plate] */
// Plate side, mm (the tag plus its one-cell white border is 158.75 mm)
robot_size = 162;
// Plate thickness, mm
robot_t = 4.0;
// Which edge of the tag (as seen from above, tag top = up) the flange hangs from
flange_edge = "bottom"; // [bottom, top, left, right]
// Flange centre along that edge, from the edge's middle, mm (+ = toward the tag's right/top)
flange_offset = 0;
// Flange width along the edge, mm (2 in)
flange_w = 50.8;
// Flange depth below the plate, mm (1.5 in)
flange_h = 38.1;
// Flange thickness, mm
flange_t = 5;
// VEX #8-32 clearance holes on the 0.5 in grid
hole_d = 4.4;
hole_pitch = 12.7;
hole_cols = 2;
hole_rows = 2;
// First hole row below the plate's back face, mm
hole_first = 12.7;
// Ribs at the flange ends, running to the far edge, mm
rib_t = 3;
rib_end_h = 3;

$fn = 32;

half = tag_size / 2;
border = tag_size / 8;                     // one cell of white around the black square
assert(robot_size >= tag_size + 2 * border - 0.01, "robot plate cuts into the tag's white border");
assert(floor_size / 2 - notch_depth >= half + border, "seam notches cut into the tag's white border");
assert(abs(rects[0][0]) <= half + 0.01, "rects must lie inside the black square");

// ---------------------------------------------------------------- shared

// Cells grown by `weld` so black cells touching only at a corner overlap instead of
// meeting along a zero-width edge (which makes neither part a valid solid).
weld = 0.002;

module black_squares(h = inlay) {
    for (r = rects) translate([r[0] - weld, r[1] - weld, 0]) cube([r[2] - r[0] + 2 * weld, r[3] - r[1] + 2 * weld, h]);
}

// Text and arrow are mirrored in x like the tag, so they read correctly from the face.
module face_text(s, size, y, h = inlay) {
    translate([0, y, 0]) mirror([1, 0, 0]) linear_extrude(h)
        text(s, size = size, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
}

// ---------------------------------------------------------------- floor

floor_margin = (floor_size - tag_size) / 2 - border;   // white margin outside the tag's border

module floor_marks(h = inlay) {
    // arrow toward the planner's top wall (tag top = +y), in the top margin
    m = floor_margin;
    y0 = half + border + 1.2;
    linear_extrude(h) polygon([[-0.4 * m, y0], [0.4 * m, y0], [0, y0 + 0.75 * m]]);
    face_text(label, 0.55 * m, -(half + border + m / 2), h);
}

module floor_body() {
    s = floor_size;
    difference() {
        translate([-s / 2, -s / 2, 0]) cube([s, s, floor_t]);
        for (a = [0, 90, 180, 270]) rotate([0, 0, a])
            translate([0, s / 2, -1]) linear_extrude(floor_t + 2)
                polygon([[-notch_width / 2, 0.01], [notch_width / 2, 0.01], [0, -notch_depth]]);
    }
}

// ---------------------------------------------------------------- robot

// Model x is mirrored from the face view, so the face's right edge is model -x.
flange_angle = flange_edge == "bottom" ? 0 : flange_edge == "top" ? 180 :
               flange_edge == "right" ? -90 : 90;
// +offset means toward the tag's right (bottom/top edges) or top (left/right edges), seen
// from the face; along the bottom edge the face's right is model -x.
flange_dx = flange_edge == "bottom" ? -flange_offset : flange_edge == "top" ? -flange_offset :
            flange_edge == "right" ? -flange_offset : flange_offset;

module robot_flange() {
    s = robot_size;
    y_in = -s / 2 + flange_t;              // the flange's inner face
    difference() {
        union() {
            translate([flange_dx - flange_w / 2, -s / 2, robot_t]) cube([flange_w, flange_t, flange_h]);
            // ribs at both ends of the flange, tapering to the far edge
            for (sx = [-1, 1]) {
                x = flange_dx + sx * (flange_w / 2 - rib_t / 2);
                hull() {
                    translate([x - rib_t / 2, y_in - 0.01, robot_t - 0.01]) cube([rib_t, 0.01, flange_h]);
                    translate([x - rib_t / 2, s / 2 - 2, robot_t - 0.01]) cube([rib_t, 0.01, rib_end_h]);
                }
            }
        }
        for (c = [0 : hole_cols - 1], r = [0 : hole_rows - 1])
            translate([flange_dx + (c - (hole_cols - 1) / 2) * hole_pitch, -s / 2 - 1,
                       robot_t + hole_first + r * hole_pitch])
                rotate([-90, 0, 0]) cylinder(d = hole_d, h = flange_t + 2);
    }
}

module robot_body() {
    s = robot_size;
    translate([-s / 2, -s / 2, 0]) cube([s, s, robot_t]);
    rotate([0, 0, flange_angle]) robot_flange();
    // id on the back of the plate (raised, white), readable when looking at the back
    translate([0, 0, robot_t - 0.01]) linear_extrude(0.8)
        text(label, size = 14, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
}

// ---------------------------------------------------------------- parts

module black_part() {
    black_squares();
    if (kind == "floor") floor_marks();
}

module white_part() {
    difference() {
        if (kind == "floor") floor_body(); else robot_body();
        // the black part occupies these volumes (cut through the face by 0.01 mm)
        translate([0, 0, -0.01]) {
            black_squares(inlay + 0.01);
            if (kind == "floor") floor_marks(inlay + 0.01);
        }
    }
}

if (part == "black") black_part();
else if (part == "white") white_part();
else {
    color("white") white_part();
    color("black") translate([0, 0, -0.02]) black_part();
}
