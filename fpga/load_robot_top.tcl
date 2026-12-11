# load_robot_top.tcl
# Ken Tu / Ivan Jimenez Pineda, E155 Final Project
#
# Loads the robot_top design (with wheel-speed telemetry) into the open
# Lattice Radiant project and runs the full build to a .bin bitstream.
#
# How to use:
#   1. Put this file and the design files in the same folder
#      (e.g. Downloads), or edit SRC below to point at that folder.
#   2. In Radiant, open your project, click the "Tcl Console" tab.
#   3. Type:   source "C:/Users/ktu/Downloads/mainfpga/load_robot_top.tcl"
#      (adjust the path to wherever you saved this file)
#
# Files already in the project are skipped automatically (catch blocks),
# so it is safe to run more than once.
#
# NOT loaded, on purpose:
#   pins.pcf / robot_pins.pcf  - Jacquard/IceStorm format; Radiant uses .pdc
#   robot_top.bin              - that is a build OUTPUT, not a source
#   motorcontroller.sv, spi_controller_fsm.sv, rotation_driver_*.sv
#                              - the separate motorcontroller design; it
#                                needs the my_spi IP and would fight
#                                robot_top for "top module". Load those
#                                only in the motorcontroller project.

# --- Where the design files are. The script searches these folders for
# --- robot_top.sv and uses the first match. Edit if yours is elsewhere.
set candidates {
    "C:/Users/ktu/Downloads/mainfpga"
    "C:/Users/ktu/Downloads"
    "C:/Users/ktu/Documents/final project"
    "C:/Users/ktu/Documents/E155-Final-Project-/fpga"
    "C:/Users/ktu/Desktop"
}
set SRC ""
foreach dir $candidates {
    if {[file exists "$dir/robot_top.sv"]} { set SRC $dir; break }
}
if {$SRC eq ""} {
    puts "ERROR: robot_top.sv not found in any candidate folder."
    puts "Edit the 'candidates' list at the top of this script."
    return
}
puts "Using source folder: $SRC"

set IMPL impl_1

# --- Design sources for robot_top ---
set files {
    robot_top.sv
    spi_rx.sv
    mecanum_mixer.sv
    wheel_driver.sv
    counter.sv
    quadrature_encoder.sv
    speed_monitor.sv
}

foreach f $files {
    if {[catch {prj_add_source -impl $IMPL "$SRC/$f"} msg]} {
        puts "SKIP $f  ($msg)"
    } else {
        puts "ADDED $f"
    }
}

# --- Pin constraints (Radiant format). NOTE: must be the UPDATED
# --- robot_pins.pdc that includes quad_encoder[3:0] and sdo pins. ---
if {[catch {prj_add_source -impl $IMPL "$SRC/robot_pins.pdc"} msg]} {
    puts "SKIP robot_pins.pdc  ($msg)"
} else {
    puts "ADDED robot_pins.pdc"
}

# --- Make robot_top the top module ---
if {[catch {prj_set_top_module -impl $IMPL robot_top} msg]} {
    puts "NOTE: could not set top module automatically ($msg)."
    puts "Right-click robot_top.sv in the File List -> Set as Top Module."
} else {
    puts "Top module set to robot_top"
}

prj_save
puts "DONE loading. Running the full build: synthesis -> map -> place & route -> bitstream..."

# Radiant 2026.1 rejects lowercase stage names ("not a valid milestone
# name"); try the known spellings for each stage until one is accepted.
proc run_stage {label names} {
    puts "=== $label ==="
    foreach n $names {
        if {![catch {prj_run $n -impl impl_1} msg]} {
            puts "OK ($n)"
            return 1
        }
        puts "  tried '$n': $msg"
    }
    puts "ERROR: no spelling of the $label stage was accepted -- see above."
    return 0
}

run_stage "Synthesis"     {Synthesis}
run_stage "Map"           {Map map}
run_stage "Place & Route" {PlaceAndRoute PAR}
run_stage "Export"        {Export export}

puts "Build finished -- the .bin bitstream is in the impl_1 folder."
puts "Check the pinout report: quad_encoder on 4/48/47/2, sdo on 12."
puts "Upload with openFPGALoader, but keep the known-good robot_top.bin"
puts "safe until this build is bench-tested (Demo Day is tomorrow)."
