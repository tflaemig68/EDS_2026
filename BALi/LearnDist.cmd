@echo off
rem Lokales Skript aus dem Projekt starten. Keine dauerhafte Aenderung der Richtlinie.
powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0LearnDist.ps1" %*
pause
