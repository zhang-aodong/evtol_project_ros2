[CmdletBinding()]
param([string]$Config='', [switch]$Execute, [switch]$Actors, [switch]$NewSession,
    [ValidateSet('gnss_imu','gnss_imu_5g','camera_imu','dgnss_imu','dgnss_imu_5g','dgnss_imu_5g_lidar_camera')][string]$LocalizationMode,
    [switch]$UseFusedState, [switch]$GnssOutage, [Nullable[double]]$LandingPlaneZEnuM,
    [ValidateRange(0,500)][Nullable[double]]$ImuBufferMs, [switch]$ReplayOnly)
$ErrorActionPreference='Stop'
$root=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
if (-not $Config) { $Config=Join-Path $root 'config\targeting.yaml' }
. "$PSScriptRoot\activate.ps1"
if ($ReplayOnly -and ($Execute -or $Actors -or $NewSession -or $UseFusedState)) {
    throw 'Replay uses the recorded session and only launches the estimator and evaluator.'
}
if (($UseFusedState -or $GnssOutage -or $null -ne $LandingPlaneZEnuM -or $null -ne $ImuBufferMs) -and -not $LocalizationMode) {
    throw 'Specify -LocalizationMode when overriding experiment parameters.'
}
if ($LocalizationMode) {
    $options = @('--config', $Config, '--mode', $LocalizationMode)
    if ($UseFusedState) { $options += '--fused' }
    if ($GnssOutage) { $options += '--outage' }
    if ($null -ne $LandingPlaneZEnuM) {
        $options += '--landing-plane-z-enu-m', $LandingPlaneZEnuM.ToString([Globalization.CultureInfo]::InvariantCulture)
    }
    if ($null -ne $ImuBufferMs) {
        $options += '--imu-buffer-ms', $ImuBufferMs.ToString([Globalization.CultureInfo]::InvariantCulture)
    }
    $Config = & python -m evtol_localization.settings @options
    if ($LASTEXITCODE -ne 0) { throw 'Failed to prepare localization configuration.' }
    Write-Host "Localization experiment config: $Config"
}
if ($ReplayOnly) {
    & ros2 launch evtol_bringup ego_localization_replay.launch.py "config:=$Config"
    if ($LASTEXITCODE -ne 0) { throw 'Replay estimator launch failed.' }
    return
}
if ($NewSession) {
    & python "$PSScriptRoot\prepare_targeting.py" --config $Config --new-session
    if ($LASTEXITCODE -ne 0) { throw 'Session initialization failed.' }
}
& ros2 launch evtol_bringup target_experiment.launch.py "config:=$Config" "execute:=$($Execute.IsPresent.ToString().ToLower())" "actors:=$($Actors.IsPresent.ToString().ToLower())"
if ($LASTEXITCODE -ne 0) { throw 'Experiment launch failed.' }
