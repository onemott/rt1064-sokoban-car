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

$jerkAccField = '(?:JERK_ACC\([^\)]+\)|\([^\)]+\))'
$jerkDecField = '(?:[0-9.]+\s*\*\s*)?(?:JERK_DEC\([^\)]+\)|\([^\)]+\))'
$initializerCells = [regex]::Matches(
    $defaults,
    '\{\s*[0-9.]+f\s*,\s*[0-9.]+f\s*,\s*[0-9.]+f\s*,\s*[0-9.]+f\s*,' +
    "\s*$jerkAccField\s*,\s*$jerkDecField\s*\}")
if ($initializerCells.Count -ne 12) {
    throw "Expected twelve NORMAL/DUCT profile cells with explicit jerk fields"
}

foreach ($helper in @(
    '#define JERK_ACC(v_max, a_acc)  (((a_acc) * (a_acc)) / (v_max))',
    '#define JERK_DEC(v_max, a_dec)  (((a_dec) * (a_dec)) / (v_max))'
)) {
    if (-not $defaults.Contains($helper)) {
        throw "Missing compile-time jerk helper: $helper"
    }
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
    'isnan(val) || isinf(val) || val <= 0.0f',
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
