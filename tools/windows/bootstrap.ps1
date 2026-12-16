# Windows PowerShell 5.1 entry point. No machine-wide policy/PATH changes.
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
try {
    if (![Environment]::Is64BitOperatingSystem -or
        ($env:PROCESSOR_ARCHITECTURE -ne 'AMD64' -and $env:PROCESSOR_ARCHITEW6432 -ne 'AMD64')) {
        throw 'CGCS requires an x64 Windows PC.'
    }
    Set-Location -LiteralPath (Split-Path (Split-Path $PSScriptRoot))
    $tools = if ($env:CGCS_TOOLS_DIR) { [IO.Path]::GetFullPath($env:CGCS_TOOLS_DIR) } else { Join-Path $PWD 'build\tools' }
    $env:CGCS_TOOLS_DIR = $tools
    $portable = Join-Path $tools 'python-3.12.10\tools\python.exe'
    $candidates = @($portable)
    $candidates += @(Get-Command python.exe -All -CommandType Application -ErrorAction SilentlyContinue |
        Where-Object { $_.Source -notlike '*\Microsoft\WindowsApps\*' } | ForEach-Object { $_.Source })
    foreach ($version in '312','311','313','310','314') {
        $candidates += "$env:LocalAppData\Programs\Python\Python$version\python.exe","$env:ProgramFiles\Python$version\python.exe"
    }
    if ($env:CGCS_PORTABLE_PYTHON -eq '1') { $candidates = @($portable) }
    $python = $null
    foreach ($file in ($candidates | Select-Object -Unique)) {
        if (!(Test-Path -LiteralPath $file -PathType Leaf)) { continue }
        & $file -I -B -c 'import sys, venv, ensurepip; sys.exit(not (sys.maxsize>2**32 and (3,10)<=sys.version_info[:2]<=(3,14)))'
        if ($LASTEXITCODE -eq 0) { $python = $file; break }
    }
    if (!$python) {
        if ($args -contains '--check' -or $args -contains '--help') {
            Write-Host 'Python 3.10-3.14 x64 missing. Run build.bat to download a private Python runtime.'
            exit 2
        }
        Write-Host 'Downloading Python 3.12.10 x64 from NuGet for this build...'
        [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
        $url = 'https://api.nuget.org/v3-flatcontainer/python/3.12.10/python.3.12.10.nupkg'
        $sha = '0eb85c2dfccccf1b17352de4c397f69194035b7d37149eacc16f1147d93de3b8'
        [IO.Directory]::CreateDirectory($tools) | Out-Null
        $archive = Join-Path $tools 'python-3.12.10.zip'
        if (!(Test-Path -LiteralPath $archive) -or (Get-FileHash -LiteralPath $archive).Hash -ne $sha) {
            Invoke-WebRequest -UseBasicParsing -Uri $url -OutFile $archive -TimeoutSec 240
        }
        if ((Get-FileHash -LiteralPath $archive).Hash -ne $sha) { throw 'Python archive checksum mismatch.' }
        Expand-Archive -LiteralPath $archive -DestinationPath (Join-Path $tools 'python-3.12.10') -Force
        $python = $portable
    }
    & $python -I -B -u 'tools\windows\build.py' @args
    exit $LASTEXITCODE
} catch {
    [Console]::Error.WriteLine("CGCS bootstrap failed: " + $_.Exception.Message)
    exit 1
}
