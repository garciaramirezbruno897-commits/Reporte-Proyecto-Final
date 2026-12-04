@echo off
cd /d "%~dp0.."
if not exist build mkdir build
for %%T in (tb_route_engine tb_fsm_intersection tb_top tb_uart) do (
  echo ===== %%T =====
  iverilog -g2005-sv -s %%T -o build\%%T.vvp rtl\*.v tb\%%T.v
  if errorlevel 1 exit /b 1
  cd build
  vvp %%T.vvp
  if errorlevel 1 exit /b 1
  cd ..
)
echo TODAS LAS PRUEBAS TERMINARON.
