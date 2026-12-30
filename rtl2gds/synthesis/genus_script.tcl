set_db init_lib_search_path ../lib/
set_db init_hdl_search_path ../rtl/
read_libs slow_vdd1v0_basicCells.lib

read_hdl {pe_mac.v gemm_core_16pe.v}
elaborate gemm_core_16pe
check_design -unresolved

read_sdc ../constraints/constraints_top.sdc

set_db syn_generic_effort medium
set_db syn_map_effort medium
set_db syn_opt_effort medium

syn_generic
syn_map
syn_opt

file mkdir reports
file mkdir outputs

report_timing -max_paths 10 > reports/report_timing.rpt
report_power                > reports/report_power.rpt
report_area                 > reports/report_area.rpt
report_gates                > reports/report_gates.rpt
report_qor                  > reports/report_qor.rpt

write_hdl > outputs/gemm_core_16pe_netlist.v
write_sdc > outputs/gemm_core_16pe_sdc.sdc
write_sdf -timescale ns -nonegchecks -recrem split -edges check_edge -setuphold split > outputs/gemm_core_16pe_delays.sdf

puts "=== GENUS SYNTHESIS DONE ==="
exit
