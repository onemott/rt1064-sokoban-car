$bytes = [System.IO.File]::ReadAllBytes('D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\debug.log')
$text = [System.Text.Encoding]::GetEncoding('GBK').GetString($bytes)
$lines = $text -split "`r`n"

$current_boxes = [ordered]@{}
$current_boxes['10,3'] = 'A'
$current_boxes['9,4'] = 'B'
$current_boxes['9,12'] = 'C'

$targets_log = @{
    '5,3' = 'T0'
    '2,15' = 'T1'
    '11,7' = 'T2'
}

$box_push_log = @{
    'A' = @()
    'B' = @()
    'C' = @()
    '?' = @()
}

$total_push_moves = 0
$total_walk_moves = 0

for ($i = 0; $i -lt $lines.Count; $i++) {
    if ($lines[$i] -match '\[MOVE EXEC\] path=(\S+) from=\((\d+),(\d+)\) to=\((\d+),(\d+)\) action=(\d+) idx=(\d+)/(\d+)') {
        $path = $matches[1]
        $fr = [int]$matches[2]; $fc = [int]$matches[3]
        $tr = [int]$matches[4]; $tc = [int]$matches[5]
        $act = [int]$matches[6]
        $idx = [int]$matches[7]; $tot = [int]$matches[8]

        $cr = $fr; $cc = $fc
        foreach ($ch in $path.ToCharArray()) {
            $nr = $cr; $nc = $cc
            switch ($ch) {
                'U' { $nr-- }
                'D' { $nr++ }
                'L' { $nc-- }
                'R' { $nc++ }
            }
            $box_key = "$nr,$nc"
            if ($act -eq 1) {
                if ($current_boxes.Contains($box_key)) {
                    $box_id = $current_boxes[$box_key]
                    $br = $nr; $bc = $nc
                    switch ($ch) {
                        'U' { $br-- }
                        'D' { $br++ }
                        'L' { $bc-- }
                        'R' { $bc++ }
                    }
                    $new_box_key = "$br,$bc"
                    $current_boxes.Remove($box_key)
                    $current_boxes[$new_box_key] = $box_id
                    $total_push_moves++
                    $idx_s = "$idx/$tot"
                    $entry = "L$($i+1) idx ${idx_s}: push $ch box $box_id raw ($($nr-2),$($nc-1)) -> raw ($($br-2),$($bc-1))"
                    $box_push_log[$box_id] += $entry
                } else {
                    $total_push_moves++
                    $idx_s = "$idx/$tot"
                    $entry = "L$($i+1) idx ${idx_s}: PUSH dir $ch but no box at log ($nr,$nc)! raw ($($nr-2),$($nc-1))"
                    $box_push_log['?'] += $entry
                }
            } else {
                $total_walk_moves++
            }
            $cr = $nr; $cc = $nc
        }
    }
}

Write-Host '=== Box A push history ==='
$n = 0
foreach ($e in $box_push_log['A']) { $n++; Write-Host "  $n. $e" }
if ($n -eq 0) { Write-Host '  (none)' }
Write-Host ''

Write-Host '=== Box B push history ==='
$n = 0
foreach ($e in $box_push_log['B']) { $n++; Write-Host "  $n. $e" }
if ($n -eq 0) { Write-Host '  (none)' }
Write-Host ''

Write-Host '=== Box C push history ==='
$n = 0
foreach ($e in $box_push_log['C']) { $n++; Write-Host "  $n. $e" }
if ($n -eq 0) { Write-Host '  (none)' }
Write-Host ''

if ($box_push_log['?'].Count -gt 0) {
    Write-Host '=== Unrecognized pushes (potential bugs) ==='
    foreach ($e in $box_push_log['?']) { Write-Host "  $e" }
    Write-Host ''
}

Write-Host '=== Final box positions ==='
foreach ($k in $current_boxes.Keys) {
    $parts = $k -split ','
    $r = [int]$parts[0]; $c = [int]$parts[1]
    $raw_r = $r - 2; $raw_c = $c - 1
    $tgt_str = ''
    foreach ($t in $targets_log.Keys) {
        if ($t -eq $k) { $tgt_str = ' [on target ' + $targets_log[$t] + ']'; break }
    }
    Write-Host "  box $($current_boxes[$k]) log ($r,$c) = raw ($raw_r,$raw_c)$tgt_str"
}

Write-Host ''
Write-Host '=== Move stats ==='
Write-Host "  total push moves: $total_push_moves"
Write-Host "  total walk moves: $total_walk_moves"
$ratio = if ($total_walk_moves -gt 0) { [math]::Round($total_push_moves / $total_walk_moves, 3) } else { 'N/A' }
Write-Host "  push/walk ratio: $ratio"
