file mkdir reports
file mkdir outputs

set_db init_power_nets VDD
set_db init_ground_nets VSS

read_mmmc gemm.view
read_physical -lef {../lef/gsclib045_tech.lef ../lef/gsclib045_macro.lef}
read_netlist ../synthesis/outputs/gemm_core_16pe_netlist.v -top gemm_core_16pe
init_design

set_db design_process_node 45
set_db timing_analysis_type ocv
set_db timing_analysis_cppr both
set_multi_cpu_usage -local_cpu 4

connect_global_net VDD -type pg_pin -pin_base_name VDD -inst_base_name *
connect_global_net VSS -type pg_pin -pin_base_name VSS -inst_base_name *

# 1. Floorplan (utilization 0.65, 10um core margin for power rings)
create_floorplan -core_margins_by die -site CoreSite -core_density_size 1 0.65 10.0 10.0 10.0 10.0
assign_io_pins
write_db outputs/01_floorplan.enc

# 2. Power Planning (Rings + Stripes + Standard Cell Rails)
# Spacing set to 1.5um to satisfy Metal10/Metal11 ParallelRunLength >= 1.25um rule
set_db add_rings_skip_shared_inner_ring none
set_db add_rings_avoid_short 1
set_db add_rings_ignore_rows 0
set_db add_rings_extend_over_row 0

add_rings -type core_rings -jog_distance 0.6 -threshold 0.6 \
    -nets {VDD VSS} -follow core \
    -layer {bottom Metal11 top Metal11 right Metal10 left Metal10} \
    -width 1.5 -spacing 1.5 -offset 1.5

add_stripes -nets {VDD VSS} -layer Metal10 -direction vertical \
    -width 0.8 -spacing 1.5 -set_to_set_distance 30 \
    -block_ring_top_layer_limit Metal11 -block_ring_bottom_layer_limit Metal9 \
    -pad_core_ring_top_layer_limit Metal11 -pad_core_ring_bottom_layer_limit Metal9 \
    -max_same_layer_jog_length 0.44 -merge_stripes_value 0.6

route_special -connect core_pin \
    -layer_change_range { Metal1(1) Metal11(11) } \
    -block_pin_target nearest_target \
    -core_pin_target first_after_row_end \
    -allow_jogging 1 \
    -crossover_via_layer_range { Metal1(1) Metal11(11) } \
    -nets { VDD VSS } \
    -allow_layer_change 1 \
    -target_via_layer_range { Metal1(1) Metal11(11) }

write_db outputs/02_powerplan.enc

# 3. Placement & Pre-CTS Optimization
place_opt_design
write_db outputs/03_place_opt.enc
report_timing -max_paths 5 > reports/03_place_timing.rpt

# 4. Clock Tree Synthesis (CTS)
create_clock_tree_spec
ccopt_design
write_db outputs/04_post_cts.enc
report_clock_trees > reports/04_cts_summary.rpt
report_timing -max_paths 5 > reports/04_cts_setup_timing.rpt
report_timing -early -max_paths 5 > reports/04_cts_hold_timing.rpt

# 5. Detail Routing & Post-Route Optimization (Setup + Hold)
set_db route_design_with_timing_driven true
set_db route_design_with_si_driven true
set_db design_top_routing_layer Metal11
set_db design_bottom_routing_layer Metal1
route_design -global_detail

reset_parasitics
set_db extract_rc_engine post_route
set_db extract_rc_effort_level low
extract_rc

set_db opt_hold_target_slack 0.03
opt_design -post_route -setup
opt_design -post_route -hold

# 6. Add Filler Cells
set_db add_fillers_cells {FILL64 FILL32 FILL16 FILL8 FILL4 FILL2 FILL1}
add_fillers

# Refresh post-route RC extraction for signoff STA & SPEF export
extract_rc

# 7. Signoff Checks & Reports
check_drc -out_file reports/05_drc.rpt
check_connectivity -out_file reports/05_connectivity.rpt
report_area > reports/05_post_route_area.rpt
report_power > reports/05_post_route_power.rpt
report_summary -out_dir reports/summary
report_timing -max_paths 10 > reports/05_post_route_setup.rpt
report_timing -early -max_paths 10 > reports/05_post_route_hold.rpt

# 8. Export Final Database, Netlist, SPEF, and GDSII
write_db outputs/05_final_pnr.enc
write_netlist outputs/gemm_core_16pe_physical.v
write_parasitics -spef_file outputs/gemm_core_16pe.spef -rc_corner rccorners
write_stream outputs/gemm_core_16pe.gds -unit 2000 -mode ALL

puts "=== INNOVUS PNR & GDSII DONE ==="
exit
