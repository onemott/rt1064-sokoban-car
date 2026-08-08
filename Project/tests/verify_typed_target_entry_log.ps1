param(
    [Parameter(Mandatory = $true)]
    [string]$Path
)

$violations = @()
$pushCount = 0
$terminalEntryCount = 0
$completionCount = 0

foreach ($line in Get-Content -LiteralPath $Path) {
    if ($line -notmatch '^\[SDBG_AI\] step=' -or
        $line -notmatch 'action=PUSH_BOX') {
        continue
    }

    $pushCount++
    if ($line -notmatch
        'obj=([A-J]).*obj_move=[^:]+:\((\d+),(\d+)\)->\((\d+),(\d+)\) delivered=(\d)') {
        $violations += "unparsed push: $line"
        continue
    }

    $boxType = [int][char]$Matches[1] - [int][char]'A'
    $startRow = [int]$Matches[2]
    $startCol = [int]$Matches[3]
    $endRow = [int]$Matches[4]
    $endCol = [int]$Matches[5]
    $delivered = [int]$Matches[6]
    if ($delivered -eq 1) {
        $terminalEntryCount++
    }
    if ($line -match 'delta=box:[A-J]:.*:on->done') {
        $completionCount++
    }

    $targetPart = (($line -split ' targets=', 2)[1] -split ' status=', 2)[0]
    $targetPattern =
        '(?<declared>[A-Za-z0-9])@\((?<row>\d+),(?<col>\d+)\):v[01]:r(?<real>[A-Za-z0-9-])'
    foreach ($target in [regex]::Matches($targetPart, $targetPattern)) {
        $targetId = $target.Groups['real'].Value
        if ($targetId -eq '-') {
            $targetId = $target.Groups['declared'].Value
        }
        if ($targetId -notmatch '^[0-9]$') {
            $violations += "unsupported target id '$targetId'"
            continue
        }
        $targetType = [int][char]$targetId - [int][char]'0'
        if ($targetType -ne $boxType) {
            continue
        }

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
                "undelivered box type $boxType crosses matching target ($targetRow,$targetCol)"
        }
    }
}

Write-Output (
    "path=$Path pushes=$pushCount terminal_entries=$terminalEntryCount " +
    "completions=$completionCount violations=$($violations.Count)"
)
$violations | ForEach-Object { Write-Output $_ }
if ($violations.Count -gt 0) {
    exit 1
}
exit 0
