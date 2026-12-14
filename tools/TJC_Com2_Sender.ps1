<#
TJC 串口屏 PC 端模拟发送器（仿 ESP32 的 TJC_Task）
====================================================
用电脑 COM2 口按淘晶驰 USART HMI 协议发送和 ESP32 一样的一批指令，
方便脱离 ESP32、单独验证屏幕/接线，或在串口助手里看发送内容。

发送内容与固件 main.c 的 TJC_Task 一致：
  - 每 100ms 一批，共 23 条指令，每条以 0xFF 0xFF 0xFF 结尾
  - 默认先做开机流程：等 2s -> 波特率握手(115200/38400/9600 各发 3 次 baud=115200)
    -> 冲缓冲 -> 链路自检 n0.val=666/j0.val=66 x5 -> 扫表 0->100->0
  - 然后进入周期刷新，数值用正弦波模拟（方便看屏幕是否在动）

用法（在 cmd 里）：
  TJC_Com2_Sender.bat                       默认 COM2 / 115200
  TJC_Com2_Sender.bat -SkipBoot             跳过开机流程，直接发数据
  TJC_Com2_Sender.bat -DryRun               不开串口，只在屏幕上打印要发的字节
  TJC_Com2_Sender.bat -Port COM4            换串口
  TJC_Com2_Sender.bat -Baud 9600            数据阶段改用 9600（屏幕须同速率）

注意：
  1. 确认 COM2 是 TTL 电平的 USB 转串口，不是主板 RS-232（±12V 会损坏屏幕 RX）。
  2. 接线：USB-TTL 的 TX -> 屏幕 RX，GND 必须共地；屏幕 TX 可不接。
  3. 跑之前关掉占着 COM2 的串口助手，否则打开失败。
#>
param(
    [string]$Port = "COM2",
    [int]$Baud = 115200,
    [int]$BootDelayMs = 2000,
    [switch]$SkipBoot,
    [switch]$DryRun
)

$ErrorActionPreference = "Stop"
$script:sp = $null

# ---------------- 指令拼接 ----------------
function New-CmdBuffer {
    return New-Object System.Text.StringBuilder
}

# 追加一条指令：ASCII 内容 + 0xFF 0xFF 0xFF（TJC 协议固定结尾）
function Add-Cmd {
    param([System.Text.StringBuilder]$Sb, [string]$Cmd)
    [void]$Sb.Append($Cmd)
    [void]$Sb.Append([char]0xFF)
    [void]$Sb.Append([char]0xFF)
    [void]$Sb.Append([char]0xFF)
}

# 控制台预览：把 0xFF 显示成 '|'，和 ESP32 的调试镜像一致
function Format-Preview {
    param([System.Text.StringBuilder]$Sb)
    return $Sb.ToString().Replace([string][char]0xFF, "|")
}

function Send-Sb {
    param([System.Text.StringBuilder]$Sb)
    if ($DryRun) { return }
    # Latin-1: 每个字符一一对应一个字节，0xFF 原样发出去
    $bytes = [System.Text.Encoding]::GetEncoding(28591).GetBytes($Sb.ToString())
    $script:sp.Write($bytes, 0, $bytes.Length)
}

function Send-Raw {
    param([byte[]]$Bytes)
    if ($DryRun) { return }
    $script:sp.Write($Bytes, 0, $Bytes.Length)
}

# ---------------- 数值工具（和 C 的整数截断一致） ----------------
function To-I {
    param([double]$v)
    return [int][Math]::Truncate($v)
}

function Clamp-I {
    param([int]$v, [int]$min, [int]$max)
    if ($v -lt $min) { return $min }
    if ($v -gt $max) { return $max }
    return $v
}

# ---------------- 打开串口 ----------------
if (-not $DryRun) {
    $script:sp = New-Object System.IO.Ports.SerialPort(
        $Port, $Baud, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $script:sp.WriteTimeout = 2000
    try {
        $script:sp.Open()
        Write-Host ("[open] {0} 已打开: {1} 8N1" -f $Port, $Baud) -ForegroundColor Green
    } catch {
        Write-Host ("[error] 打开 {0} 失败: {1}" -f $Port, $_.Exception.Message) -ForegroundColor Red
        Write-Host "        请关闭占用该串口的程序，或确认端口号是否正确。"
        exit 1
    }
} else {
    Write-Host "[dry-run] 不打开串口，只打印将要发送的内容" -ForegroundColor Yellow
}

try {
    # ================= 开机流程（与 ESP32 TJC_Task 一致） =================
    if (-not $SkipBoot) {
        Write-Host ("[boot] 等待 {0} ms（屏幕开机动画期间会丢指令）" -f $BootDelayMs)
        Start-Sleep -Milliseconds $BootDelayMs

        Write-Host "[boot] 波特率握手: 依次按 115200 / 38400 / 9600 发送 baud=115200"
        foreach ($b in @(115200, 38400, 9600)) {
            if (-not $DryRun) { $script:sp.BaudRate = $b }
            for ($i = 0; $i -lt 3; $i++) {
                $sb = New-CmdBuffer
                Add-Cmd $sb "baud=115200"
                Send-Sb $sb
                Start-Sleep -Milliseconds 50
            }
            Start-Sleep -Milliseconds 100
        }
        if ($Baud -ne 115200) {
            Write-Host ("[warn] 握手会把屏幕切到 115200，但数据阶段设的是 {0}" -f $Baud) -ForegroundColor Yellow
        }
        if (-not $DryRun) { $script:sp.BaudRate = $Baud }

        # 冲掉屏幕解析缓存里可能残留的半条指令
        Send-Raw ([byte[]](0xFF, 0xFF, 0xFF))
        Start-Sleep -Milliseconds 50

        # 链路自检：屏幕显示 666 / 66 就说明 PC->屏幕 链路通
        Write-Host "[boot] 链路自检: n0.val=666 / j0.val=66 x5"
        for ($i = 0; $i -lt 5; $i++) {
            $sb = New-CmdBuffer
            Add-Cmd $sb "n0.val=666"
            Add-Cmd $sb "j0.val=66"
            Add-Cmd $sb "n1.val=66"
            Send-Sb $sb
            Start-Sleep -Milliseconds 200
        }
        Start-Sleep -Milliseconds 1500

        # 扫表自检：n0/n1/j0/j1/j2 三角波 0 -> 100 -> 0，约 1.5 秒
        Write-Host "[boot] 扫表: n0/n1/j0/j1/j2 0 -> 100 -> 0"
        for ($i = 0; $i -le 30; $i++) {
            if ($i -le 15) { $v = To-I ($i * 100.0 / 15.0) }
            else { $v = To-I ((30 - $i) * 100.0 / 15.0) }
            $sb = New-CmdBuffer
            Add-Cmd $sb "n0.val=$v"
            Add-Cmd $sb "j0.val=$v"
            Add-Cmd $sb "n1.val=$v"
            Add-Cmd $sb "j1.val=$v"
            Add-Cmd $sb "j2.val=$v"
            Send-Sb $sb
            Start-Sleep -Milliseconds 50
        }
    }

    # ================= 100ms 周期刷新（与 ESP32 同一批 23 条指令） =================
    Write-Host ""
    Write-Host "开始 100ms 周期刷新（Ctrl+C 停止）"
    Write-Host ""

    $t0 = [DateTime]::UtcNow
    $count = 0
    $maxBatches = if ($DryRun) { 3 } else { [int]::MaxValue }

    while ($count -lt $maxBatches) {
        # 顺手把屏幕回传的字节打出来（bkcmd>=1 时屏幕会回 FF FF FF 或错误码）
        if ($script:sp -ne $null -and $script:sp.IsOpen -and $script:sp.BytesToRead -gt 0) {
            $rn = $script:sp.BytesToRead
            $rb = New-Object byte[] $rn
            [void]$script:sp.Read($rb, 0, $rn)
            $hex = ($rb | ForEach-Object { $_.ToString("X2") }) -join " "
            Write-Host ("[rx] {0} B: {1}" -f $rn, $hex) -ForegroundColor Cyan
        }

        $t = ([DateTime]::UtcNow - $t0).TotalSeconds

        # ---- 模拟传感器数据（换算公式与固件一致） ----
        $ax = 0.60 * [Math]::Sin(0.7 * $t)    # g，前进方向
        $ay = 0.40 * [Math]::Cos(0.5 * $t)    # g，横向
        $roll = 1.50 * [Math]::Sin(0.3 * $t)  # 度
        $pitch = 1.20 * [Math]::Cos(0.4 * $t) # 度

        $speed = 60.0 + 55.0 * [Math]::Sin(0.2 * $t)       # km/h
        $motor_rpm = $speed * 45.36                         # 43:11齿比、18寸胎：约45.36rpm/(km/h)
        $torque_pct = 50.0 + 45.0 * [Math]::Sin(0.6 * $t)  # 0~100
        $brake_pct = 50.0 + 50.0 * [Math]::Sin(0.9 * $t + 1.0)
        $ts_v = 398.0 + 4.0 * [Math]::Sin(0.1 * $t)        # V
        $ts_a = 120.0 + 30.0 * [Math]::Sin(0.15 * $t)      # A
        $steer = 25.0 * [Math]::Sin(0.25 * $t)             # 度

        $n0 = To-I $speed
        $rpm_pct = Clamp-I (To-I ($motor_rpm / 5500.0 * 100.0)) 0 100
        $torque_i = Clamp-I (To-I $torque_pct) 0 100
        $brake_i = Clamp-I (To-I $brake_pct) 0 100
        $p1x = Clamp-I (To-I (90.0 - $ay / 2.0 * 65.0)) 25 155
        $p1y = Clamp-I (To-I (265.0 - $ax / 2.0 * 65.0)) 200 330
        $p4x = Clamp-I (To-I (840.0 + $roll / 2.0 * 65.0)) 775 905
        $p4y = Clamp-I (To-I (260.0 + $pitch / 2.0 * 65.0)) 195 325
        $x3 = To-I ([Math]::Sqrt($ax * $ax + $ay * $ay) * 100.0)
        $x6 = To-I ([Math]::Sqrt($roll * $roll + $pitch * $pitch) * 100.0)
        $x0 = To-I ($ts_v * 10.0)
        $x1 = To-I ($ts_a * 10.0)
        $steer_i = Clamp-I (To-I $steer) (-180) 180
        $wh = 15200 + (To-I ($t * 25.0))

        # ---- 拼帧：顺序与固件 TJC_Task 完全一致 ----
        $sb = New-CmdBuffer
        Add-Cmd $sb "n0.val=$n0"           # 车速
        Add-Cmd $sb "n16.val=0"            # 控制器报警
        Add-Cmd $sb "j2.val=$rpm_pct"      # 后轮转速条
        Add-Cmd $sb "j1.val=$torque_i"     # 油门条
        Add-Cmd $sb "n2.val=$torque_i"     # 油门百分比
        Add-Cmd $sb "j0.val=$brake_i"      # 刹车条
        Add-Cmd $sb "n1.val=$brake_i"      # 刹车数值(与j0绑定)
        Add-Cmd $sb "x0.val=$x0"           # TS 电压 x10
        Add-Cmd $sb "x1.val=$x1"           # TS 电流 x10
        Add-Cmd $sb "n3.val=$wh"           # 累计电量 Wh
        Add-Cmd $sb "n4.val=$steer_i"      # 转向角
        Add-Cmd $sb "n12.val=35"           # 水温 I3
        Add-Cmd $sb "n14.val=37"           # 水温 I4
        Add-Cmd $sb "n11.val=31"           # 电池温度(=最高电芯)
        Add-Cmd $sb "n13.val=55"           # 电机温度
        Add-Cmd $sb "n15.val=48"           # 电控温度
        Add-Cmd $sb "n17.val=31"           # 最高电芯温度
        Add-Cmd $sb "n18.val=29"           # 最低电芯温度
        Add-Cmd $sb "p1.x=$p1x"            # 加速度指针 X
        Add-Cmd $sb "p1.y=$p1y"            # 加速度指针 Y
        Add-Cmd $sb "p4.x=$p4x"            # 角度指针 X
        Add-Cmd $sb "p4.y=$p4y"            # 角度指针 Y
        Add-Cmd $sb "x3.val=$x3"           # 总 G x100
        Add-Cmd $sb "x6.val=$x6"           # 总姿态角 x100

        $blen = $sb.Length # 全部是 ASCII/单字节，字符数 = 字节数

        Send-Sb $sb
        Write-Host ("[{0,6}] {1,3} B  {2}" -f $count, $blen, (Format-Preview $sb))

        $count++
        if ($count -lt $maxBatches) { Start-Sleep -Milliseconds 100 }
    }
}
finally {
    if ($script:sp -ne $null) {
        try { if ($script:sp.IsOpen) { $script:sp.Close() } } catch { }
    }
    Write-Host ""
    Write-Host "已退出，串口已关闭。"
}
