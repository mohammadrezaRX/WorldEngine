@echo off
setlocal
set "ROOT=E:\World Engine"
set "EXE=%ROOT%\Build\bin\Release\YourWorldSandbox.exe"
set "LOG=%ROOT%\Build\YourWorldSandbox_diagnostic.log"
cd /d "%ROOT%"
echo ================================================
echo Your World Engine - startup diagnostic
echo Executable: %EXE%
echo Working dir: %CD%
echo Log file: %LOG%
echo ================================================
if not exist "%EXE%" (
  echo ERROR: Sandbox executable not found.
  pause
  exit /b 2
)
"%EXE%" > "%LOG%" 2>&1
set "RESULT=%ERRORLEVEL%"
>> "%LOG%" echo.
>> "%LOG%" echo [ProcessExitCode] %RESULT%
echo.
echo --------- Sandbox output ---------
type "%LOG%"
echo ----------------------------------
echo Exit code: %RESULT%
echo Full log saved to: %LOG%
pause
endlocal
