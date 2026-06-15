$bytes = [System.IO.File]::ReadAllBytes('D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\debug.log')
$text = [System.Text.Encoding]::GetEncoding('GBK').GetString($bytes)
$lines = $text -split "`r`n"

$current_boxes = [ordered]@{}
$current_boxes['10,3'] = 'A'
$current_boxes['9,4'] = 'B'
$current_boxes['9,12'] = 'C'

$targets_log = @{}
$targets_log['5,3'] = 'T0'
$targets_log['2,15'] = 'T1'
$targets_log['11,7'] = 'T2'

Write-Host '=== Box B 链路 push 事件 (逐 box 净位移) ==='
$box_push_count = @{'A'=0; 'B'=0; 'C'=0; '?'=0}
$box_push_log = @{}

for ($i=151; $i -lt 264; $i++) {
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
            if ($current_boxes.Contains($box_key) -and $act -eq 1) {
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
                if (-not $box_push_log.ContainsKey($box_id)) {
                    $box_push_log[$box_id] = @()
                }
                $box_push_log[$box_id] += "$ch from ($($nr-2),$($nc-1)) to ($($br-2),$($bc-1))"
                $box_push_count[$box_id]++
            }
            $cr = $nr; $cc = $nc
        }
    }
}

Write-Host ''
Write-Host '=== 各 box 的 push 步骤 ==='
foreach ($bid in @('A','B','C')) {
    Write-Host "--- Box $bid (push $($box_push_count[$bid]) 步) ---"
    if ($box_push_log.ContainsKey($bid)) {
        $n = 0
        foreach ($entry in $box_push_log[$bid]) {
            $n++
            Write-Host "  $n. $entry"
        }
    }
}

Write-Host ''
Write-Host '=== 收尾 box 位置 ==='
foreach ($k in $current_boxes.Keys) {
    $parts = $k -split ','
    $r = [int]$parts[0]; $c = [int]$parts[1]
    Write-Host "  box $($current_boxes[$k]) log ($r,$c) = raw ($($r-2),$($c-1))"
}

Write-Host ''
Write-Host '=== 路径质量指标 ==='
Write-Host "  Box A push $($box_push_count['A']) 步"
Write-Host "  Box B push $($box_push_count['B']) 步"
Write-Host "  Box C push $($box_push_count['C']) 步"
Write-Host "  总 push $($box_push_count['A']+$box_push_count['B']+$box_push_count['C']) 步"
