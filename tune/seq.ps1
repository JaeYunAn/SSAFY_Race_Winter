# 시험 주행 여러 번을 차례로: powershell -File tune\seq.ps1 [-tune <json>] -label <글> -maps "10,10,31,31,61,61,61,61"
# 주행 하나가 끝날 때마다 tune\STOP / tune\STOP.txt 를 확인하고, 끝나면 개발 맵 판정을 출력함
param([string]$tune, [string]$label, [string]$maps)
Set-Location (Split-Path -Parent $PSScriptRoot)
$env:PYTHONIOENCODING = "utf-8"
foreach ($m in $maps.Split(",")) {
    if ((Test-Path tune\STOP) -or (Test-Path tune\STOP.txt)) { "STOP found"; break }
    if ($tune) {
        .\.venv\Scripts\python.exe tune\run_trial.py $m --tune $tune --label $label
    } else {
        .\.venv\Scripts\python.exe tune\run_trial.py $m --label $label
    }
}
.\.venv\Scripts\python.exe tune\loop_util.py judge $label dev
