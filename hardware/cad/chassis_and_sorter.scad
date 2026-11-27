// Screw-Bot Parametric Chassis, 70mm Halbach Drum & 15-deg Stepped Sorter
// Overall envelope: 280mm (L) x 240mm (W) x 95mm (H) (<= 98mm cap, < 105mm car clearance)

chassis_len = 280;
chassis_wid = 240;
ground_clr  = 6.0;
pan_thick   = 8.0;
total_h     = 95.0;

drum_od     = 70.0;
drum_wid    = 180.0;
chute_len   = 140.0;
chute_angle = 15.0;

module floor_pan() {
    translate([0, -chassis_wid/2, ground_clr])
        cube([chassis_len, chassis_wid, pan_thick]);
}

module magnetic_drum() {
    translate([42, -drum_wid/2, ground_clr + drum_od/2])
        rotate([-90, 0, 0])
            cylinder(d=drum_od, h=drum_wid, $fn=64);
}

module stepped_chute() {
    // Starts at 72mm height behind drum, slopes down 15 deg over 140mm
    translate([80, -55, 72])
        rotate([0, chute_angle, 0])
            difference() {
                cube([chute_len, 110, 4]);
                // Bin 1 pass-through slot (8.0 mm width, M3-M4)
                translate([25, 20, -1]) cube([28, 70, 6]);
                // Bin 2 pass-through slot (11.5 mm width, M5-M6)
                translate([70, 20, -1]) cube([32, 70, 6]);
            }
}

module top_deck() {
    translate([75, -chassis_wid/2, total_h - 3])
        cube([chassis_len - 75, chassis_wid, 3]);
}

union() {
    color("SlateGray") floor_pan();
    color("SteelBlue") magnetic_drum();
    color("DarkOrange") stepped_chute();
    color("DimGray", 0.5) top_deck();
}
