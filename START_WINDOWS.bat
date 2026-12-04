@echo off
cd /d "%~dp0"
py tools\control_center.py
if errorlevel 1 pause
