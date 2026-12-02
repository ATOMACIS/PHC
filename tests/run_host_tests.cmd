@echo off
setlocal
set "PHC_ROOT=%~dp0.."
set "PHC_VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
set "PHC_VS_PATH="
for /f "usebackq tokens=*" %%i in (`"%PHC_VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "PHC_VS_PATH=%%i"
if not defined PHC_VS_PATH (
  echo MSVC C compiler not found. Install Visual Studio C++ build tools.
  exit /b 1
)
call "%PHC_VS_PATH%\VC\Auxiliary\Build\vcvars64.bat" >nul
if not "%errorlevel%"=="0" exit /b 1
set "PHC_TEST_OUT=%PHC_ROOT%\Objects\host-tests"
if not exist "%PHC_TEST_OUT%" mkdir "%PHC_TEST_OUT%"
cl.exe /nologo /W4 /WX /TC /std:c11 /utf-8 /I "%PHC_ROOT%\User" "%~dp0task_control_test.c" /Fo"%PHC_TEST_OUT%\task_control_test.obj" /Fe"%PHC_TEST_OUT%\task_control_test.exe"
if not "%errorlevel%"=="0" exit /b 1
"%PHC_TEST_OUT%\task_control_test.exe"
if not "%errorlevel%"=="0" exit /b 1
rem Suppress only existing firmware's MSVC float/narrowing conversion warnings.
cl.exe /nologo /W3 /WX /wd4244 /wd4305 /TC /std:c11 /utf-8 /I "%~dp0host" /I "%PHC_ROOT%\User" /I "%PHC_ROOT%\Hardware" /I "%PHC_ROOT%\System" "%~dp0task_runtime_test.c" /Fo"%PHC_TEST_OUT%\task_runtime_test.obj" /Fe"%PHC_TEST_OUT%\task_runtime_test.exe"
if not "%errorlevel%"=="0" exit /b 1
"%PHC_TEST_OUT%\task_runtime_test.exe"
if not "%errorlevel%"=="0" exit /b 1
cl.exe /nologo /W4 /WX /TC /std:c11 /utf-8 /I "%~dp0host" /I "%PHC_ROOT%\Hardware" "%~dp0motor_output_test.c" /Fo"%PHC_TEST_OUT%\motor_output_test.obj" /Fe"%PHC_TEST_OUT%\motor_output_test.exe"
if not "%errorlevel%"=="0" exit /b 1
"%PHC_TEST_OUT%\motor_output_test.exe"
if not "%errorlevel%"=="0" exit /b 1
echo All host tests passed. Hardware and ARM build are separate checks.
exit /b 0
