# 9장 시뮬레이션 이미테이션 러닝 전체 실행: 시연 생성 → ACT 학습 → 평가
#   powershell -ExecutionPolicy Bypass -File run_pipeline.ps1 [-Episodes 100] [-Steps 30000] [-EvalEpisodes 20]
# 진행 상황: logs\run_*.log
param([int]$Episodes = 100, [int]$Steps = 30000, [int]$EvalEpisodes = 20)

# Windows PowerShell 5.1은 Python 경고(stderr)를 오류로 취급해 Stop이면 스크립트가 죽는다 → Continue + cmd 리디렉션
$ErrorActionPreference = "Continue"
Set-Location $PSScriptRoot
$env:PYTHONIOENCODING = "utf-8"
$env:PYTHONUNBUFFERED = "1"
$ik = Join-Path $PSScriptRoot "..\.venv\Scripts\so101-ik.exe"
New-Item -ItemType Directory -Force logs | Out-Null
$log = Join-Path $PSScriptRoot ("logs\run_" + (Get-Date -Format yyyyMMdd_HHmm) + ".log")

function Write-Log($msg) { "[$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')] $msg" | Out-File -Append -Encoding utf8 $log }
function Invoke-Step($name, [string[]]$argv) {
    Write-Log "===== $name 시작: so101-ik $($argv -join ' ')"
    cmd /c "`"$ik`" $($argv -join ' ') >> `"$log`" 2>&1"
    if ($LASTEXITCODE -ne 0) { Write-Log "===== $name 실패 (종료 코드 $LASTEXITCODE)"; exit $LASTEXITCODE }
    Write-Log "===== $name 완료"
}

if (Test-Path data\so101_pick_place\meta\info.json) {
    Write-Log "기존 데이터셋 data\so101_pick_place 사용 (생성 건너뜀)"
} else {
    Invoke-Step "시연 생성" @("generate", "--episodes", "$Episodes")
}
Invoke-Step "ACT 학습" @("train", "--steps", "$Steps")
Invoke-Step "평가" @("infer", "--episodes", "$EvalEpisodes")
Write-Log "===== 전체 완료"
