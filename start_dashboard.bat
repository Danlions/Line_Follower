@echo off
title Line Follower Fire-Fighter Dashboard
cd /d "%~dp0"
echo Menjalankan Dashboard di http://localhost:8080 ...
python -u dashboard\server.py
pause
