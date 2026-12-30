@echo off
rem Lokales Skript aus dem Projekt starten. Keine dauerhafte Aenderung der Richtlinie.
powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0LearnDist.ps1" -Continuous -Compact %*
rem V3.26: Nach Q direkt schliessen, nur Fehler zum Lesen stehenlassen.
if errorlevel 1 (
    pause
    exit /b 1
)
