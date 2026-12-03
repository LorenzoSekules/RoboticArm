@echo off
rem Runs MSC Nastran on antenna_30m_free.bdf (written by the VLA scripts)
cd /d "%~dp0"
rem the Nastran launcher needs the wmic shim on recent Windows builds
set "COMSPEC=C:\Users\l.sekules\Documents\PhD\Previous projects\Ricardo\Assembling\VLA\tools\nastran_shim\nastran_comspec_shim.exe"
"C:\Program Files\MSC.Software\MSC_Nastran\2022.2\bin\nastran.exe" antenna_30m_free.bdf scr=yes old=no memory=2gb
