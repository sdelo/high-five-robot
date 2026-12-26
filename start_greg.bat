@echo off
rem Start Greg: runs tools\highfive.py (the camera reader, hand finder and web page) and opens the page.
rem Close this window, or press Ctrl+C in it, to stop Greg and free the camera's video stream.
rem If the router hands the boards new addresses, delete the two address lines below: the program then
rem finds them by name (highfive-arm.local / highfive-cam.local), a little slower.
cd /d "%~dp0"
set ARM_HOST=192.168.1.96
set CAM_IP=192.168.1.67
title Greg (close this window to stop him)
start "" /min cmd /c "timeout /t 8 /nobreak >nul & start http://localhost:8091"
.venv\Scripts\python.exe -u tools\highfive.py %CAM_IP%
echo.
echo Greg stopped.
pause
