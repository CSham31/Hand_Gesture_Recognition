@echo off
rem builds BOOT.bin for the SD card. run it in the Windows VM (bootgen comes with Vitis).
rem it copies the input files from the Mac folder to a local folder first, because bootgen is happier with local paths.

set SRC=\\Mac\Home\Code\masters\Semester1\Embedded\Mini_project
set W=C:\Lab\sd_boot
if not exist %W% mkdir %W%

copy /Y "%SRC%\implementation\vitis_dfx\DFX_v2\export\DFX_v2\sw\boot\fsbl.elf" %W%\fsbl.elf
copy /Y "%SRC%\reports\impl_cnn\IMU_top_wrapper.bit" %W%\IMU_top_wrapper.bit
copy /Y "%SRC%\reports\impl_cnn\IMU_top_i_rp_nn_rp_nn_cnn_inst_0_partial.bit.bin" %W%\cnn_partial.bin
copy /Y "%SRC%\reports\impl_snn\IMU_top_i_rp_nn_rp_nn_snn_inst_0_partial.bit.bin" %W%\snn_partial.bin
copy /Y "%SRC%\implementation\vitis_dfx\dfx_swap_test\build\dfx_swap_test.elf" %W%\dfx_swap_test.elf
copy /Y "%SRC%\implementation\sd_boot\boot.bif" %W%\boot.bif

rem find bootgen in the install folders
set BG=
for %%P in ("C:\AMDDesignTools\2026.1\Vitis\bin\bootgen.exe" "C:\AMDDesignTools\2026.1\Vitis\bin\bootgen.bat" "C:\AMDDesignTools\2026.1\Vivado\bin\bootgen.bat" "C:\AMDDesignTools\2026.1\Vivado\bin\bootgen.exe") do if exist %%P if not defined BG set BG=%%~P
if not defined BG (
  echo bootgen not found. open the Vitis command prompt and run:  bootgen -arch zynq -image boot.bif -o BOOT.bin -w on
  exit /b 1
)

cd /d %W%
call "%BG%" -arch zynq -image boot.bif -o BOOT.bin -w on
if errorlevel 1 exit /b 1

copy /Y %W%\BOOT.bin "%SRC%\implementation\sd_boot\BOOT.bin"
echo done. BOOT.bin is in implementation\sd_boot on the Mac.
