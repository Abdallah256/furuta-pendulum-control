@echo off
rem Double-click: starts MATLAB in this folder and opens the Furuta dashboard.
rem (Starts a new MATLAB; if MATLAB is already open, type furuta_dashboard there instead.)
start "" matlab -sd "%~dp0." -r "furuta_dashboard"
