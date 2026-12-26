param(
    [Parameter(Mandatory=$true)][ValidatePattern('^COM[0-9]+$')][string]$Port,
    [ValidateSet('track','silence','duplicate','invalid','older','badcrc')][string]$Mode='silence',
    [int]$Dx=120,[int]$Dy=60,[uint32]$Start=1,
    [ValidateSet('red','blue')][string]$Color='red',
    [switch]$DryRun
)
$ErrorActionPreference='Stop'
$lines = & python (Join-Path $PSScriptRoot 'vision.py') --wire --mode $Mode --dx $Dx --dy $Dy --start $Start --color $Color
if ($LASTEXITCODE -ne 0) { throw 'Encoder failed' }
$frames = foreach ($line in $lines) {
    $t,$hex = $line.Split(' ')
    [byte[]]$b = @()
    if ($hex -ne '-') {
        if ($hex.Length -ne 70) { throw 'Frame length error' }
        $b = for ($i=0;$i -lt 70;$i+=2) { [Convert]::ToByte($hex.Substring($i,2),16) }
    }
    [PSCustomObject]@{ms=[int]$t; data=$b}
}
if ($DryRun) {
    Write-Output "Samples=$($frames.Count) First=$([BitConverter]::ToString($frames[0].data))"
    return
}
$link = [System.IO.Ports.SerialPort]::new($Port,115200,[System.IO.Ports.Parity]::None,8,[System.IO.Ports.StopBits]::One)
try {
    $link.WriteTimeout=300
    $link.Open()
    Start-Sleep -Milliseconds 1700
    $clock = [Diagnostics.Stopwatch]::StartNew()
    foreach ($f in $frames) {
        $sleep = $f.ms - $clock.ElapsedMilliseconds
        if ($sleep -gt 0) { Start-Sleep -Milliseconds $sleep }
        if ($f.data.Length) { $link.Write($f.data,0,$f.data.Length) }
        if ($link.BytesToRead) { [Console]::Write($link.ReadExisting()) }
    }
} finally { $link.Dispose() }
