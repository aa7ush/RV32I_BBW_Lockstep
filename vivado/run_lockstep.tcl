set part_name  "xc7a35tcpg236-1"
set top_module "bbw_lockstep_soc"
set rtl_dir    "E:/RV32I_BBW_Lockstep/rtl"
set out_dir    "E:/RV32I_BBW_Lockstep/vivado/out"

file mkdir $out_dir

read_verilog [glob $rtl_dir/*.v]
read_xdc "E:/RV32I_BBW_Lockstep/vivado/lockstep.xdc"

synth_design -top $top_module -part $part_name -mode out_of_context -flatten_hierarchy none
write_checkpoint -force $out_dir/post_synth.dcp

opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force $out_dir/post_route.dcp

report_utilization -hierarchical -file $out_dir/utilization_post_route.rpt
report_timing_summary -delay_type max -max_paths 5 -file $out_dir/timing_post_route.rpt
report_power -file $out_dir/power_post_route.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set target_period 10.000
set fmax [expr {1000.0 / ($target_period - $wns)}]

puts "\n=========================================="
puts " LOCKSTEP SOC RESULTS: $top_module ($part_name)"
puts " Target Clock Period : $target_period ns"
puts " Worst Negative Slack: $wns ns"
puts [format " Maximum Frequency   : %.2f MHz" $fmax]
puts "==========================================\n"