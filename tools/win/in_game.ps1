# Prints one line about the foreground window: process, window rect, rect of its monitor, whether that is the primary monitor.
#   <process> <left> <top> <right> <bottom> <mleft> <mtop> <mright> <mbottom> <primary 0|1>
$ErrorActionPreference = 'Stop'
Add-Type -Namespace W -Name U -MemberDefinition @'
[DllImport("user32.dll")] public static extern IntPtr GetForegroundWindow();
[DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out RECT r);
[DllImport("user32.dll")] public static extern uint GetWindowThreadProcessId(IntPtr h, out uint pid);
[DllImport("user32.dll")] public static extern IntPtr MonitorFromWindow(IntPtr h, uint flags);
[DllImport("user32.dll")] public static extern bool GetMonitorInfo(IntPtr m, ref MI mi);
[StructLayout(LayoutKind.Sequential)] public struct RECT { public int l, t, r, b; }
[StructLayout(LayoutKind.Sequential)] public struct MI { public int size; public RECT mon, work; public uint flags; }
'@
$h = [W.U]::GetForegroundWindow()
if ($h -eq [IntPtr]::Zero) { exit 0 }   # no foreground window (locked screen): no line
$r = New-Object W.U+RECT; [void][W.U]::GetWindowRect($h, [ref]$r)
$p = 0; [void][W.U]::GetWindowThreadProcessId($h, [ref]$p)
$mi = New-Object W.U+MI; $mi.size = [Runtime.InteropServices.Marshal]::SizeOf($mi)
[void][W.U]::GetMonitorInfo([W.U]::MonitorFromWindow($h, 2), [ref]$mi)
$n = (Get-Process -Id $p -ErrorAction SilentlyContinue).ProcessName
"{0} {1} {2} {3} {4} {5} {6} {7} {8} {9}" -f $n, $r.l, $r.t, $r.r, $r.b, $mi.mon.l, $mi.mon.t, $mi.mon.r, $mi.mon.b, ($mi.flags -band 1)
