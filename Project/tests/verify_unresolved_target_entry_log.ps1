param(
    [Parameter(Mandatory = $true)]
    [string]$Path
)

$violations = @()
$pushCount = 0
$previousFrame = $null

foreach ($line in Get-Content -LiteralPath $Path) {
    if ($line -notmatch '^\[SDBG_AI\] step=') {
        continue
    }

    if ($line -match 'action=PUSH_BOX') {
        $pushCount++
        if ($null -eq $previousFrame) {
            $violations += "push has no preceding replay frame: $line"
        } elseif ($line -notmatch
            'obj=([A-J]).*obj_move=[^:]+:\((\d+),(\d+)\)->\((\d+),(\d+)\)') {
            $violations += "unparsed push: $line"
        } else {
            $boxId = $Matches[1]
            $startRow = [int]$Matches[2]
            $startCol = [int]$Matches[3]
            $endRow = [int]$Matches[4]
            $endCol = [int]$Matches[5]
            $targetPart = (($previousFrame -split ' targets=', 2)[1] -split ' status=', 2)[0]
            $targetPattern =
                '[A-Za-z0-9]@\((?<row>\d+),(?<col>\d+)\):v0:r-'

            foreach ($target in [regex]::Matches($targetPart, $targetPattern)) {
                $targetRow = [int]$target.Groups['row'].Value
                $targetCol = [int]$target.Groups['col'].Value
                $onRowSegment = $startRow -eq $endRow -and
                    $targetRow -eq $startRow -and
                    $targetCol -ge [Math]::Min($startCol, $endCol) -and
                    $targetCol -le [Math]::Max($startCol, $endCol)
                $onColSegment = $startCol -eq $endCol -and
                    $targetCol -eq $startCol -and
                    $targetRow -ge [Math]::Min($startRow, $endRow) -and
                    $targetRow -le [Math]::Max($startRow, $endRow)
                if ($onRowSegment -or $onColSegment) {
                    $violations +=
                        "box $boxId enters unresolved target ($targetRow,$targetCol)"
                }
            }
        }
    }

    $previousFrame = $line
}

Write-Output (
    "path=$Path pushes=$pushCount " +
    "unresolved_target_entries=$($violations.Count)"
)
$violations | ForEach-Object { Write-Output $_ }
if ($violations.Count -gt 0) {
    exit 1
}
exit 0
