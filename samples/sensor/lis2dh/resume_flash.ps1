# Resume the target core using J-Link Commander and the packaged script.
# This script will attempt to locate JLink.exe in common install locations
# or via the PATH (Get-Command). It then invokes the provided .jlink script.

param(
    [string]$JLinkPath
)

$Script = "c:\ncs\main\zephyr\samples\sensor\lis2dh\flash_resume.jlink"

# Candidate locations to try (common 64/32-bit install paths)
$candidates = @( 
    "C:\Program Files (x86)\SEGGER\JLink\JLink.exe",
    "C:\Program Files\SEGGER\JLink\JLink.exe"
)

$JLink = $null
if ($JLinkPath) {
    if (Test-Path $JLinkPath) { $JLink = $JLinkPath } else { Write-Error "Provided JLinkPath '$JLinkPath' does not exist."; exit 1 }
} else {
    foreach ($p in $candidates) {
        if (Test-Path $p) { $JLink = $p; break }
    }

    if (-not $JLink) {
        $cmds = Get-Command JLink.exe -ErrorAction SilentlyContinue
        if ($cmds) {
            foreach ($c in $cmds) {
                if ($c.Path -match 'SEGGER') { $JLink = $c.Path; break }
            }
        }
    }

    if (-not $JLink) {
        Write-Error "JLink.exe not found. Please install the SEGGER J-Link tools or provide the path via -JLinkPath."
        Write-Error "Tried: $($candidates -join ', ' ) and PATH lookup (SEGGER only)."
        exit 1
    }
}

Write-Output "Using JLink at: $JLink"
& $JLink -CommanderScript $Script
