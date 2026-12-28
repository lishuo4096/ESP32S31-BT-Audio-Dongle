$ErrorActionPreference = 'Stop'
$HostDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$DistDir = Join-Path $HostDir 'dist'
New-Item -ItemType Directory -Force -Path $DistDir | Out-Null

$Gcc = 'C:\mingw64\bin\gcc.exe'
$Windres = 'C:\mingw64\bin\windres.exe'
if (-not (Test-Path $Gcc)) {
    $Gcc = (Get-Command gcc -ErrorAction Stop).Source
    $Windres = (Get-Command windres -ErrorAction Stop).Source
}

$ResObj = Join-Path $DistDir 'app.res'
$OutExe = Join-Path $DistDir 'ESP32S31_IAP_Tool.exe'
$SrcC   = Join-Path $HostDir 's31_iap_tool.c'
$SrcRc  = Join-Path $HostDir 'app.rc'

& $Windres -i $SrcRc -O coff -o $ResObj
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $Gcc -std=c11 -O2 -Wall -Wextra -Werror `
    -municode -mwindows `
    -o $OutExe $SrcC $ResObj `
    -lsetupapi -lwinusb -lcomctl32 -lcomdlg32 -lshell32 -lgdi32 -luser32
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Remove-Item -Force $ResObj -ErrorAction SilentlyContinue
$Item = Get-Item $OutExe
Write-Host ("Built {0} ({1:N0} bytes)" -f $Item.FullName, $Item.Length)
