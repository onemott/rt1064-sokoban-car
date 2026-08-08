param(
    [string]$SourcePath = (Join-Path $PSScriptRoot '..\CODE\solver_debug.cpp')
)

$ErrorActionPreference = 'Stop'

$source = Get-Content -LiteralPath $SourcePath -Raw

$required = @(
    '#include "solver_completion_policy.h"',
    'static volatile bool dbg_solution_complete = false;',
    'dbg_solution_complete = solver_replay_solution_complete(',
    'solver->game_mode != GAME_MODE_CLASSIC',
    'dbg_solution_complete ? 1 : 0',
    'dbg_solution_complete ? "YES" : "NO"'
)
foreach ($pattern in $required) {
    if ($source.IndexOf($pattern, [StringComparison]::Ordinal) -lt 0) {
        throw "Missing solver completion wiring invariant: $pattern"
    }
}

$resetCount = [regex]::Matches(
    $source,
    'dbg_solution_complete\s*=\s*false').Count
if ($resetCount -lt 3) {
    throw 'Solution completion state is not reset on declaration, load, and solve.'
}

$threadStart = $source.IndexOf('static void dbg_solve_thread_entry(void* param)')
$threadEnd = $source.IndexOf('static void dbg_auto_thread_entry(void* param)', $threadStart)
if ($threadStart -lt 0 -or $threadEnd -le $threadStart) {
    throw 'Unable to isolate solver debug thread implementation.'
}
$threadBody = $source.Substring($threadStart, $threadEnd - $threadStart)
$solveOrder = $threadBody.IndexOf('solver->solve()', [StringComparison]::Ordinal)
$completionOrder = $threadBody.IndexOf(
    'dbg_solution_complete = solver_replay_solution_complete(',
    [StringComparison]::Ordinal)
$destructorOrder = $threadBody.IndexOf('solver->~SemanticSolver()', [StringComparison]::Ordinal)
if ($solveOrder -lt 0 -or $completionOrder -le $solveOrder -or
    $destructorOrder -le $completionOrder) {
    throw 'Replay completion is not derived after solve and before solver destruction.'
}

$headerStart = $source.IndexOf('static void dbg_ai_print_header(void)')
$headerEnd = $source.IndexOf('static void dbg_print_task_span_stats(', $headerStart)
if ($headerStart -lt 0 -or $headerEnd -le $headerStart) {
    throw 'Unable to isolate AI schema header.'
}
$headerBody = $source.Substring($headerStart, $headerEnd - $headerStart)
if ($headerBody -notmatch 'dbg_solution_complete\s*\?\s*1\s*:\s*0' -or
    $headerBody -match 'dbg_solved\s*\?\s*1\s*:\s*0') {
    throw 'AI schema solved field is not sourced exclusively from completion state.'
}

$infoStart = $source.IndexOf('int sdbg_info(int argc, char** argv)')
$infoEnd = $source.IndexOf('int sdbg_ai(int argc, char** argv)', $infoStart)
if ($infoStart -lt 0 -or $infoEnd -le $infoStart) {
    throw 'Unable to isolate sdbg_info implementation.'
}
$infoBody = $source.Substring($infoStart, $infoEnd - $infoStart)
if ($infoBody -notmatch 'dbg_solution_complete\s*\?\s*"YES"\s*:\s*"NO"') {
    throw 'sdbg_info Solved field is not sourced from completion state.'
}

$aiStart = $source.IndexOf('int sdbg_ai(int argc, char** argv)')
$aiEnd = $source.IndexOf('MSH_CMD_EXPORT(sdbg_ai', $aiStart)
if ($aiStart -lt 0 -or $aiEnd -le $aiStart) {
    throw 'Unable to isolate sdbg_ai implementation.'
}
$aiBody = $source.Substring($aiStart, $aiEnd - $aiStart)
if ($aiBody -notmatch 'if\s*\(!dbg_solved\)') {
    throw 'Failed solve replays are no longer printable after the solve thread finishes.'
}
if ($aiBody -match 'if\s*\(!dbg_solution_complete\)') {
    throw 'sdbg_ai incorrectly rejects diagnostic replay for an incomplete solve.'
}

Write-Output 'SOLVER-COMPLETION-WIRING GREEN: finished replay access and truthful completion reporting are separated'
