$ErrorActionPreference = 'Stop'
$workspace = Split-Path -Parent $PSScriptRoot
$settings = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'settings.json') -Raw | ConvertFrom-Json
$project = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'arduino.json') -Raw | ConvertFrom-Json
$cli = Join-Path $settings.'arduino.path' $settings.'arduino.commandPath'
$fqbn = $project.board
if ($project.configuration) { $fqbn += ':' + $project.configuration }
$compileArgs = @('compile', '--fqbn', $fqbn, '--warnings', 'all')
foreach ($preference in $project.buildPreferences) {
    $compileArgs += @('--build-property', ($preference -join '='))
}
$compileArgs += (Join-Path $workspace $project.sketch)
& $cli @compileArgs
exit $LASTEXITCODE
