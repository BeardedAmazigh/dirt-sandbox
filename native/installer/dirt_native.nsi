; Dirt Sandbox native engine, Windows installer (per user: no administrator rights needed).
; Built by CI from the packed preview folder (docs/NATIVE_PHASE7.md, 7.4):
;   makensis /DSRC=<folder, absolute> /DVERSION=0.7.0 /DBUILD=<n> /DOUT=<file> native/installer/dirt_native.nsi
; makensis runs on Windows or Linux. The browser's desktop build has its own (desktop/installer.nsi);
; the two install side by side.
Unicode true
SetCompressor /SOLID lzma
SetCompressorDictSize 64

!define APP "Dirt Sandbox Native"
!define EXE "dirt_native.exe"
!ifndef SRC
  !error "SRC: the packed folder (dirt_native.exe, models, sounds, checks, ...)"
!endif
!ifndef VERSION
  !define VERSION "0.7.0"
!endif
!ifndef BUILD
  !define BUILD "0"
!endif
!ifndef OUT
  !define OUT "DirtSandboxNative-Setup.exe"
!endif
!define REG "Software\DirtSandboxNative"
!define UNINST_KEY "Software\Microsoft\Windows\CurrentVersion\Uninstall\DirtSandboxNative"

Name "${APP}"
OutFile "${OUT}"
InstallDir "$LOCALAPPDATA\Programs\${APP}"
InstallDirRegKey HKCU "${REG}" "InstallDir"
RequestExecutionLevel user
BrandingText "${APP} ${VERSION} (build ${BUILD})"

VIProductVersion "${VERSION}.${BUILD}"
VIAddVersionKey "ProductName" "${APP}"
VIAddVersionKey "FileDescription" "${APP} installer"
VIAddVersionKey "FileVersion" "${VERSION}.${BUILD}"
VIAddVersionKey "ProductVersion" "${VERSION}.${BUILD}"
VIAddVersionKey "LegalCopyright" "Dirt Sandbox"

!include "MUI2.nsh"
!include "x64.nsh"
!include "WinVer.nsh"
!define MUI_ICON "../../desktop/build/icon.ico"
!define MUI_UNICON "../../desktop/build/icon.ico"
!define MUI_ABORTWARNING
!define MUI_WELCOMEPAGE_TEXT "This installs the native engine build of Dirt Sandbox for your Windows account (no administrator rights needed).$\r$\n$\r$\nIt needs 64-bit Windows 10 or 11 and a Direct3D 12 graphics card (feature level 12_0, 512 MB of video memory). The game says which card it picked, and why, when none fits.$\r$\n$\r$\nYour settings are kept between versions."
!define MUI_FINISHPAGE_RUN "$INSTDIR\${EXE}"
!define MUI_FINISHPAGE_RUN_TEXT "Start ${APP}"
!define MUI_FINISHPAGE_SHOWREADME "$INSTDIR\README.txt"
!define MUI_FINISHPAGE_SHOWREADME_TEXT "Show README.txt (controls, reports, checks)"
!define MUI_FINISHPAGE_SHOWREADME_NOTCHECKED

!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "English"
!insertmacro MUI_LANGUAGE "French"

Function .onInit
  ${IfNot} ${RunningX64}
    MessageBox MB_ICONSTOP "${APP} needs 64-bit Windows." /SD IDOK
    Abort
  ${EndIf}
  ${IfNot} ${AtLeastWin10}
    MessageBox MB_ICONSTOP "${APP} needs Windows 10 or 11 (Direct3D 12)." /SD IDOK
    Abort
  ${EndIf}
FunctionEnd

Section "Install"
  ; close a running copy so its files can be replaced
  nsExec::Exec 'taskkill /F /IM "${EXE}"'
  SetOutPath "$INSTDIR"
  ; the model packs and sounds are replaced whole (a file dropped from a version does not linger)
  RMDir /r "$INSTDIR\models"
  RMDir /r "$INSTDIR\splash"
  RMDir /r "$INSTDIR\sounds"
  File "${SRC}\${EXE}"
  File "${SRC}\dirt_slump_bench.exe"
  File "${SRC}\dirt_water_bench.exe"
  File "${SRC}\bench_compare.html"
  File "${SRC}\README.txt"
  File /r "${SRC}\models"
  File /r "${SRC}\splash"
  File /r "${SRC}\sounds"
  File /r "${SRC}\checks"
  WriteUninstaller "$INSTDIR\Uninstall.exe"

  WriteRegStr HKCU "${REG}" "InstallDir" "$INSTDIR"
  WriteRegStr HKCU "${UNINST_KEY}" "DisplayName" "${APP}"
  WriteRegStr HKCU "${UNINST_KEY}" "DisplayVersion" "${VERSION}.${BUILD}"
  WriteRegStr HKCU "${UNINST_KEY}" "Publisher" "Dirt Sandbox"
  WriteRegStr HKCU "${UNINST_KEY}" "DisplayIcon" "$INSTDIR\${EXE},0"
  WriteRegStr HKCU "${UNINST_KEY}" "InstallLocation" "$INSTDIR"
  WriteRegStr HKCU "${UNINST_KEY}" "UninstallString" '"$INSTDIR\Uninstall.exe"'
  WriteRegStr HKCU "${UNINST_KEY}" "QuietUninstallString" '"$INSTDIR\Uninstall.exe" /S'
  WriteRegDWORD HKCU "${UNINST_KEY}" "NoModify" 1
  WriteRegDWORD HKCU "${UNINST_KEY}" "NoRepair" 1

  ; shortcuts start in the install folder (reports written with a bare name land there; it is yours to write)
  SetOutPath "$INSTDIR"
  CreateShortCut "$DESKTOP\${APP}.lnk" "$INSTDIR\${EXE}"
  CreateDirectory "$SMPROGRAMS\${APP}"
  CreateShortCut "$SMPROGRAMS\${APP}\${APP}.lnk" "$INSTDIR\${EXE}"
  CreateShortCut "$SMPROGRAMS\${APP}\README.lnk" "$INSTDIR\README.txt"
  CreateShortCut "$SMPROGRAMS\${APP}\Benchmark comparison.lnk" "$INSTDIR\bench_compare.html"
  CreateShortCut "$SMPROGRAMS\${APP}\Uninstall.lnk" "$INSTDIR\Uninstall.exe"
  SetOutPath "$INSTDIR\checks"
  CreateShortCut "$SMPROGRAMS\${APP}\Check this PC (GPU tests).lnk" "$INSTDIR\checks\check_this_pc.bat"
  SetOutPath "$INSTDIR"
SectionEnd

Section "Uninstall"
  nsExec::Exec 'taskkill /F /IM "${EXE}"'
  Delete "$DESKTOP\${APP}.lnk"
  RMDir /r "$SMPROGRAMS\${APP}"
  ; only what the installer put there: reports you wrote (report.json, bench_native.json, ...) stay, and so
  ; does the folder if it holds them. Settings (%APPDATA%\DirtSandbox) are kept for a later install.
  Delete "$INSTDIR\${EXE}"
  Delete "$INSTDIR\dirt_slump_bench.exe"
  Delete "$INSTDIR\dirt_water_bench.exe"
  Delete "$INSTDIR\bench_compare.html"
  Delete "$INSTDIR\README.txt"
  RMDir /r "$INSTDIR\models"
  RMDir /r "$INSTDIR\splash"
  RMDir /r "$INSTDIR\sounds"
  Delete "$INSTDIR\checks\dirt_*_tests.exe"
  Delete "$INSTDIR\checks\check_this_pc.bat"
  RMDir /r "$INSTDIR\checks\data"
  RMDir "$INSTDIR\checks"
  Delete "$INSTDIR\Uninstall.exe"
  RMDir "$INSTDIR"
  DeleteRegKey HKCU "${UNINST_KEY}"
  DeleteRegKey HKCU "${REG}"
SectionEnd
