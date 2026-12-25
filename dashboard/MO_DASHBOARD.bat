@echo off
rem Mo bang dong ho ECU-GW (bam dup file nay).
rem Web Bluetooth chi chay tren trang https hoac http://localhost, nen bat 1 web server nho tren may.
cd /d "%~dp0"
start "ECU dashboard - dong cua so nay de tat" /min python -m http.server 8765 --bind 127.0.0.1
timeout /t 2 /nobreak >nul
if exist "%ProgramFiles%\Google\Chrome\Application\chrome.exe" (
  start "" "%ProgramFiles%\Google\Chrome\Application\chrome.exe" http://localhost:8765/
) else (
  start "" msedge http://localhost:8765/
)
