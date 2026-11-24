@echo off
powershell -ExecutionPolicy Bypass -File "%~dp0run_headless_tests.ps1" %*
