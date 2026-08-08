param(
    [Parameter(Mandatory = $true)]
    [string]$Path
)

$violations = @()
$pushCount = 0
$deliveryCount = 0

foreach ($line in Get-Content -LiteralPath $Path) {
    if ($line -notmatch '^\[SDBG_AI\] step=' -or
        $line -notmatch 'action=PUSH_BOX') {
        continue
    }

    $pushCount++
    if ($line -notmatch 'obj_move=[^:]+:\((\d+),(\d+)\)->\((\d+),(\d+)\) delivered=(\d)') {
        $violations += "unparsed push: $line"
        continue
    }

    $startRow = [int]$Matches[1]
    $startCol = [int]$Matches[2]
    $endRow = [int]$Matches[3]
    $endCol = [int]$Matches[4]
    $delivered = [int]$Matches[5]
    if ($delivered -eq 1) {
        $deliveryCount++
        continue
    }

    $targetPart = (($line -split ' targets=', 2)[1] -split ' status=', 2)[0]
    foreach ($target in [regex]::Matches($targetPart, '@\((\d+),(\d+)\)')) {
        $targetRow = [int]$target.Groups[1].Value
        $targetCol = [int]$target.Groups[2].Value
        $onRowSegment = $startRow -eq $endRow -and
            $targetRow -eq $startRow -and
            $targetCol -ge [Math]::Min($startCol, $endCol) -and
            $targetCol -le [Math]::Max($startCol, $endCol)
        $onColSegment = $startCol -eq $endCol -and
            $targetCol -eq $startCol -and
            $targetRow -ge [Math]::Min($startRow, $endRow) -and
            $targetRow -le [Math]::Max($startRow, $endRow)
        if ($onRowSegment -or $onColSegment) {
            $violations += "undelivered push crosses target ($targetRow,$targetCol)"
        }
    }
}

Write-Output "path=$Path pushes=$pushCount deliveries=$deliveryCount violations=$($violations.Count)"
$violations | ForEach-Object { Write-Output $_ }
if ($violations.Count -gt 0) {
    exit 1
}
exit 0
