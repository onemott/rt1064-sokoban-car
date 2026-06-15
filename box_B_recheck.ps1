$bytes = [System.IO.File]::ReadAllBytes('D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\debug.log')
$text = [System.Text.Encoding]::GetEncoding('GBK').GetString($bytes)
$lines = $text -split "`r`n"

# 重新核对配对关系:
# Phase 1 观察:
#   L46: box at (10,3) id='A'      -> A 这个箱子,身上写 'A'
#   L56: digit at (5,3) id='0'     -> T0 的数字是 0
#   L71: box at (9,12) id='C'      -> C 这个箱子,身上写 'C'
#   L83: digit at (2,15) id='1'    -> T1 的数字是 1
#   L84: closure infer target[2] as '2'  -> T2 的数字是 2
#
# 配对: A(=字母) 需要去数字字母与之一致的 target...
# 但 'A' 是字母,'0/1/2' 是数字? 推箱子游戏里数字和字母的对应是 1=1, 2=2... A 通常代表 10?
#
# 等等,看 L46 提示的是 box 'A' 是分类识别结果 (数字分类模型),
# 那么 box 'A' 应该对应 target 数字 'A'... 但地图里只有 '0','1','2'
#
# 看 L84 "infer target[2] as 2 by pair-count closure" — pair-count closure 是说
# 已知 (A, ?), (C, ?), (?, 0), (?, 1), 通过对偶推断剩下配对
# 即 字母 -> 数字 的对偶映射,A 和 2 / C 和 1 / 0 和 B ?
#
# 实际可能是这样:
#   box 身上写 'A' -> 分类为 '0' (因为 'A' 在字母表是第 1 个? 或某种数字字母对照)
#   等等看 OBS-P1 "accepted id='A' for box at (10,3)" — id='A' 是分类器输出
#   "accepted id='0' for digit at (5,3)" — id='0' 是 digit 识别
#   配对语义:box 身上写 'A' 但模型分类结果是 '0' -> 配 target 数字 '0'
#   所以 box 'A' -> T0
#   box 'C' -> T1 (C 在某字母表是第 3 个, 1 不对... 等等)
#
# 实际看 L46 id='A' 对应 box at (10,3),L56 id='0' 对应 digit at (5,3)
# map_2 中 box A 的 raw 位置是 (8,2),target 0 的 raw 位置是 (3,2) — 一致 ✓
#
# 同样 box 'C' (raw 7,11) 应该去 target '1' (raw 0,14) 或 '2' (raw 9,6)?
# C 在字母表是 3,但 target 是 0/1/2 — 不对应
#
# 看 L71 id='C' for box at (9,12) raw (7,11), L83 id='1' for digit at (2,15) raw (0,14)
# 实车跟踪 box C 最后到了 raw(9,6) = T2 = log(11,7) — wait 我之前脚本说 C 到 raw(9,6) = T2
# 但 L83 说 T1 是数字 '1' — 那 'C' 应该配 T1
# L84 closure:target[2] = 2 — 这是数组索引 2 (第 3 个 target) 配数字 '2'
#   target 数组: target[0]=数字 '0' (5,3), target[1]=数字 '1' (2,15), target[2]=数字 '2' (11,7)
#   这个 target[2] 的位置是 (11,7) raw (9,6)
#   但 id='C' 的 box 实际到 (9,6) 还是 (0,14)?
#
# 让我重新跟踪:从脚本输出 box C 最后到 log(11,7) raw(9,6)
# 这对应 target[2] 即 T2 — 数字是 '2'
# 那 'C' box 应该配 target 数字 '2' = T2
# 但 L83 说 target[1] (raw 0,14) 数字是 '1'
# 那 'C' box 不配 T1
#
# 'C' 配 T2 (数字 '2') — 这意味着:
#   box 'A' (raw 8,2) -> T0 (数字 '0')
#   box 'B' (raw 7,3) -> T1 (数字 '1')
#   box 'C' (raw 7,11) -> T2 (数字 '2')
#
# 字母-数字对应: A->0, B->1, C->2 (字母索引: A=0, B=1, C=2)
# 所以 box B -> T1 (raw 0,14) 是 **正确** 的配对,不是 bug!

Write-Host '=== 重新审视: 字母-数字配对语义 ==='
Write-Host ''
Write-Host '箱子上印的字母 A/B/C (0/1/2)'
Write-Host '目标点上的数字 0/1/2'
Write-Host '配对: 字母索引 = 数字 (A=0, B=1, C=2)'
Write-Host ''
Write-Host 'box A -> T0 (数字 0) - raw 8,2 -> 3,2'
Write-Host 'box B -> T1 (数字 1) - raw 7,3 -> 0,14'
Write-Host 'box C -> T2 (数字 2) - raw 7,11 -> 9,6'
Write-Host ''
Write-Host '实车执行结果 (从脚本跟踪):'
Write-Host '  box A 终点 raw (3,2) = T0 ✓'
Write-Host '  box B 终点 raw (0,14) = T1 ✓ (之前我误判这是 bug)'
Write-Host '  box C 终点 raw (9,6) = T2 ✓'
Write-Host ''
Write-Host '结论: 三个箱子配对正确,全部到位。之前的"路径质量"问题是误判。'
Write-Host ''
Write-Host '=== 重新看 box B 推箱路径 (实际是 B -> T1) ==='
Write-Host ''
Write-Host 'box B 起点 raw (7,3),终点 T1 raw (0,14) — 曼哈顿距离 = 7 + 11 = 18'
Write-Host '实际推了 20 步 (含摆位),基本合理'
