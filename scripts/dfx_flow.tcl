# dfx_flow.tcl  -  DFX flow helper for the CNN/SNN project (Vivado 2026.1, project mode)
# Run in the Vivado GUI Tcl console, with the project C:/Lab/read_imu/read_imu.xpr open:
#     source <path to this file>/dfx_flow.tcl
# (or copy the file into the VM and source it from there)
#
# Choose the stages with STAGES (edit the line below, or set it before sourcing):
#   fix      set the Pblock properties (RESET_AFTER_RECONFIG etc.), optional resize, save constraints
#   impl     re-synthesize if out of date, then reset and run impl_cnn and impl_snn
#   reports  utilization, timing, power, DRC, pr_verify, WNS/WHS summary into REPDIR
#   bit      generate the bitstreams, list partial files and sizes, make .bit.bin if bootgen is found
# The console is busy while a stage waits for a run. That is normal.

if {![info exists STAGES]} { set STAGES {fix impl reports bit} }
set JOBS    8
set REPDIR  C:/Lab/dfx_reports
# Pblock name: set it before sourcing if it is not the default, e.g.   set PB pblock_rp_nn_2
if {![info exists PB]} { set PB pblock_rp_nn }

# --- optional resize -------------------------------------------------------------------
# Set DO_RESIZE to 1 and fill NEW_RANGES with the new site ranges, for example
#   set NEW_RANGES {SLICE_X56Y0:SLICE_X111Y149 DSP48_X3Y0:DSP48_X4Y59 RAMB18_X3Y0:RAMB18_X5Y59 RAMB36_X3Y0:RAMB36_X5Y29}
# The numbers above are only an example of the format. Read the real current ranges from
# $REPDIR/pblock_properties_before.txt (written by this script) and change one edge at a time.
# Keep full clock-region heights (50 rows of slices per region) so the ranges stay frame aligned.
# The CNN needs 87 DSP, so do not remove DSP columns below about 110 sites in total.
set DO_RESIZE 0
set NEW_RANGES {}
# ---------------------------------------------------------------------------------------

file mkdir $REPDIR
proc log {m} { puts "DFXFLOW: $m" }
proc has {s} { global STAGES; return [expr {[lsearch -exact $STAGES $s] >= 0}] }
proc run_ok {r} { return [string match "*Complete*" [get_property STATUS [get_runs $r]]] }

if {[llength [get_projects -quiet]] == 0} { error "Open the project first (C:/Lab/read_imu/read_imu.xpr)" }
catch {close_design}

# ============================ stage: fix ===============================================
if {[has fix]} {
  log "stage fix: opening synth_1"
  open_run synth_1 -name synth_edit
  set pb [get_pblocks $PB]
  catch {report_property $pb -file $REPDIR/pblock_properties_before.txt}
  if {$DO_RESIZE && [llength $NEW_RANGES] > 0} {
    log "resizing $PB to $NEW_RANGES"
    resize_pblock $pb -replace -add $NEW_RANGES
  }
  set_property IS_SOFT 0 $pb
  set_property EXCLUDE_PLACEMENT 1 $pb
  set_property CONTAIN_ROUTING 1 $pb
  set_property SNAPPING_MODE ON $pb
  set_property RESET_AFTER_RECONFIG 1 $pb
  catch {report_property $pb -file $REPDIR/pblock_properties_after.txt}
  catch {report_utilization -pblocks $PB -file $REPDIR/synth_pblock_util.txt}
  save_constraints -force
  close_design
  log "stage fix done (constraints saved)"
}

# ============================ stage: impl ==============================================
if {[has impl]} {
  log "stage impl"
  if {[get_property NEEDS_REFRESH [get_runs synth_1]] || ![run_ok synth_1]} {
    log "synth_1 is out of date: re-running"
    reset_run synth_1
    launch_runs synth_1 -jobs $JOBS
    wait_on_run [get_runs synth_1]
    if {![run_ok synth_1]} { error "synth_1 failed: read the log, then re-run this stage" }
  }
  catch {reset_run impl_snn}
  catch {reset_run impl_cnn}
  launch_runs impl_cnn impl_snn -jobs $JOBS
  wait_on_run [get_runs impl_cnn]
  wait_on_run [get_runs impl_snn]
  foreach r {impl_cnn impl_snn} {
    log "$r status: [get_property STATUS [get_runs $r]]"
    if {![run_ok $r]} { error "$r did not complete: read its runme.log" }
  }
  log "stage impl done"
}

# ============================ stage: reports ===========================================
if {[has reports]} {
  log "stage reports"
  set sum [open $REPDIR/summary.csv w]
  puts $sum "run,WNS_ns,TNS_ns,WHS_ns,THS_ns,failing_setup,failing_hold"
  foreach cfg {cnn snn} {
    set r impl_$cfg
    open_run $r -name rep_$cfg
    report_utilization -hierarchical -file $REPDIR/impl_util_$cfg.txt
    catch {report_utilization -pblocks $PB -file $REPDIR/impl_pblock_util_$cfg.txt}
    report_timing_summary -delay_type min_max -max_paths 10 -file $REPDIR/impl_timing_$cfg.txt
    report_power -file $REPDIR/impl_power_$cfg.txt
    report_drc -file $REPDIR/impl_drc_$cfg.txt
    catch {report_clock_utilization -file $REPDIR/impl_clock_util_$cfg.txt}
    catch {report_pr_configuration_analysis -complexity -file $REPDIR/pr_analysis_$cfg.txt}
    set rr [get_runs $r]
    puts $sum "$r,[get_property STATS.WNS $rr],[get_property STATS.TNS $rr],[get_property STATS.WHS $rr],[get_property STATS.THS $rr],[get_property STATS.TNS_FAILING_ENDPOINTS $rr],[get_property STATS.THS_FAILING_ENDPOINTS $rr]"
    log "$r  WNS=[get_property STATS.WNS $rr] WHS=[get_property STATS.WHS $rr]"
    close_design
  }
  close $sum
  set d1 [get_property DIRECTORY [get_runs impl_cnn]]
  set d2 [get_property DIRECTORY [get_runs impl_snn]]
  pr_verify -file $REPDIR/pr_verify.txt $d1/IMU_top_wrapper_routed.dcp $d2/IMU_top_wrapper_routed.dcp
  log "stage reports done. Open $REPDIR/summary.csv and pr_verify.txt"
}

# ============================ stage: bit ===============================================
if {[has bit]} {
  log "stage bit"
  launch_runs impl_cnn impl_snn -to_step write_bitstream -jobs $JOBS
  wait_on_run [get_runs impl_cnn]
  wait_on_run [get_runs impl_snn]
  set out [open $REPDIR/bitstream_sizes.txt w]
  foreach r {impl_cnn impl_snn} {
    set d [get_property DIRECTORY [get_runs $r]]
    foreach f [lsort [glob -nocomplain -directory $d *.bit]] {
      set line "[format %-12s $r] [format %10d [file size $f]] bytes  [file tail $f]"
      puts $out $line
      log $line
    }
  }
  close $out
  # .bit.bin for the PS (xilfpga) from each partial bitstream, if bootgen is on the PATH or in the install tree
  set bg [auto_execok bootgen]
  if {$bg eq ""} {
    foreach c [glob -nocomplain C:/AMDDesignTools/2026.1/Vitis/bin/bootgen* C:/AMDDesignTools/2026.1/Vivado/bin/bootgen*] { set bg $c; break }
  }
  foreach r {impl_cnn impl_snn} {
    set d [get_property DIRECTORY [get_runs $r]]
    foreach f [glob -nocomplain -directory $d *partial*.bit] {
      set bif [file rootname $f].bif
      set fh [open $bif w]; puts $fh "all:\n\{\n\t$f\n\}"; close $fh
      if {$bg ne ""} {
        if {[catch {exec $bg -image $bif -arch zynq -process_bitstream bin -w on} res]} { log "bootgen failed for $f : $res" } else { log "made [file tail $f].bin" }
      } else {
        log "bootgen not found. Run later:  bootgen -image $bif -arch zynq -process_bitstream bin"
      }
    }
  }
  log "stage bit done. File sizes are in $REPDIR/bitstream_sizes.txt"
}
log "all selected stages finished: $STAGES"
