$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
gh auth status
if ($LASTEXITCODE) {
    gh auth login --web --hostname github.com --git-protocol https
    if ($LASTEXITCODE) { throw 'GitHub login failed' }
}
gh repo create scout-joystick --private --source=. --remote=origin --push
if ($LASTEXITCODE) { throw 'Check gh auth status and git remote -v before retrying.' }
