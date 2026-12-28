@echo off
REM Serves the dashboard on this laptop only
cd /d "%~dp0"
echo Open http://localhost:8000/ in Chrome or Edge
python -m http.server 8000 --bind 127.0.0.1
pause
