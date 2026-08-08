$ErrorActionPreference = 'Stop'

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$motionHeader = Get-Content -Raw -Encoding UTF8 (Join-Path $repoRoot 'Project\CODE\motion_model.h')
$motionSource = Get-Content -Raw -Encoding UTF8 (Join-Path $repoRoot 'Project\CODE\motion_model.c')
$defaults = Get-Content -Raw -Encoding UTF8 (Join-Path $repoRoot 'Project\CODE\motion_parameter_defaults.h')
$pwaHeader = Get-Content -Raw -Encoding UTF8 (Join-Path $repoRoot 'Project\CODE\parameter_wifi_adjustment.h')
$pwaSource = Get-Content -Raw -Encoding UTF8 (Join-Path $repoRoot 'Project\CODE\parameter_wifi_adjustment.c')

foreach ($field in @('float j_acc;', 'float j_dec;')) {
    if (-not $motionHeader.Contains($field)) {
        throw "MotionProfileConfig missing field: $field"
    }
}

foreach ($argument in @('segment_profile_cfg->j_acc', 'segment_profile_cfg->j_dec')) {
    if (-not $motionSource.Contains($argument)) {
        throw "S-curve initialization missing argument: $argument"
    }
}

$initializerCells = [regex]::Matches(
    $defaults,
    '\{\s*[0-9.]+f\s*,\s*[0-9.]+f\s*,\s*[0-9.]+f\s*,\s*[0-9.]+f\s*,' +
    '\s*\([^\)]+\)\s*,\s*\([^\)]+\)\s*\}')
if ($initializerCells.Count -ne 12) {
    throw "Expected twelve NORMAL/DUCT profile cells with explicit jerk fields"
}

if (-not $pwaHeader.Contains('#define PWA_COMBO_COUNT         (30)')) {
    throw 'PWA combo count must append three jerk pages (27..29)'
}

foreach ($combo in 27..29) {
    if (-not $pwaSource.Contains("case ${combo}:")) {
        throw "PWA source missing jerk combo $combo"
    }
}

foreach ($assignment in @(
    'int bucket = combo - 27',
    'g_profile_grid[bucket][0].j_acc = val',
    'g_profile_grid[bucket][0].j_dec = val',
    'g_profile_grid[bucket][1].j_acc = val',
    'g_profile_grid[bucket][1].j_dec = val'
)) {
    if (-not $pwaSource.Contains($assignment)) {
        throw "PWA write mapping missing: $assignment"
    }
}

Write-Output 'verify_s_curve_jerk_wiring: PASS'
