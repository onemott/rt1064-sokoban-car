$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\solver_debug.cpp'
$headerPath = Join-Path $PSScriptRoot '..\CODE\replay_object_diff.h'
$source = Get-Content -LiteralPath $sourcePath -Raw
$header = Get-Content -LiteralPath $headerPath -Raw

$requiredSource = @(
    '#include "replay_object_diff.h"',
    'dbg_same_replay_state',
    'replay_object_set_diff(a.bombs, a.bomb_count',
    'replay_object_diff_is_single_move(bomb_diff)',
    'prev->bomb_count != frame.bomb_count',
    'return "EXPLODE";'
)
foreach ($needle in $requiredSource) {
    if (-not $source.Contains($needle)) {
        throw "Replay object-diff integration is missing: $needle"
    }
}

$requiredHeader = @(
    'struct ReplayObjectSetDiff',
    'replay_object_set_contains',
    'replay_object_set_diff',
    'replay_object_diff_is_single_move',
    'replay_object_diff_is_same_set'
)
foreach ($needle in $requiredHeader) {
    if (-not $header.Contains($needle)) {
        throw "Replay object-diff policy is missing: $needle"
    }
}

if ($source -match 'map_30|map_31|map_32|map_37|PREFIX-SOURCE') {
    throw 'Replay diagnostics contain fixture-specific or temporary probe data'
}

Write-Output 'REPLAY-OBJECT-DIFF GREEN: set-based bomb matching and duplicate-frame suppression are wired'
