# run_dfx.tcl (v2) : (re)start the DFX program on the PYNQ-Z2 from XSCT.
#   source C:/Lab/run_dfx.tcl
#   dfx_show                    print the settings
#   set ::DFX(elf) C:/Lab/vitis_dfx/<app>/build/<app>.elf        (change a setting)
#   dfx_redo                    full restart: halt, full CNN bitstream, ps7_init, partials into DDR, run the ELF
#   dfx_quick                   restart only the program (use only if the CNN is loaded in the partition)
# Open the serial terminal (115200 baud) BEFORE you start.

array unset ::DFX
set ::DFX(v2)       C:/Lab/dfx_v2
set ::DFX(ps7init)  C:/Lab/vitis_dfx/DFX_v2/export/DFX_v2/hw/ps7_init.tcl
set ::DFX(elf)      C:/Lab/vitis_dfx/dfx_swap_test/build/dfx_swap_test.elf
set ::DFX(fullbit)  $::DFX(v2)/impl_cnn/IMU_top_wrapper.bit
set ::DFX(pb_cnn)   $::DFX(v2)/impl_cnn/IMU_top_i_rp_nn_rp_nn_cnn_inst_0_partial.bit.bin
set ::DFX(pb_snn)   $::DFX(v2)/impl_snn/IMU_top_i_rp_nn_rp_nn_snn_inst_0_partial.bit.bin

proc dfx_show {} {
    foreach k [lsort [array names ::DFX]] { puts [format "  %-8s %s   %s" $k $::DFX($k) [expr {[file exists $::DFX($k)] ? "" : "(not a file/folder or missing)"}]] }
}

proc dfx_cpu {} { targets -set -nocase -filter {name =~ "*Cortex-A9*#0"} }

proc dfx_check {} {
    set bad 0
    foreach k {ps7init elf fullbit pb_cnn pb_snn} {
        if {![file exists $::DFX($k)]} { puts "DFX: MISSING $k: $::DFX($k)"; incr bad }
    }
    return $bad
}

proc dfx_redo {} {
    if {[dfx_check] > 0} { puts "DFX: fix the missing files first (dfx_show, set ::DFX(name) path)"; return }
    catch {dfx_cpu; stop}
    puts "DFX: loading the full bitstream (CNN in the partition)"
    fpga -file $::DFX(fullbit)
    dfx_cpu
    catch {rst -processor}
    uplevel #0 [list source $::DFX(ps7init)]      ;# at global level: ps7_init.tcl keeps its settings in global variables
    ps7_init
    ps7_post_config
    puts "DFX: loading the partial bitstreams into DDR"
    dow -data $::DFX(pb_cnn) 0x10000000
    dow -data $::DFX(pb_snn) 0x11000000
    puts "DFX: downloading the program"
    dow $::DFX(elf)
    con
    puts "DFX: running. Watch the serial terminal (115200 baud)."
}

proc dfx_quick {} {
    dfx_cpu
    catch {stop}
    catch {rst -processor}
    dow $::DFX(elf)
    con
    puts "DFX: program restarted (PL not reloaded)"
}
puts "DFX helper v2 loaded. Run dfx_show to check the paths, then dfx_redo."
