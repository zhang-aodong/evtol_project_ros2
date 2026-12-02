[CmdletBinding()]
param([Parameter(Mandatory=$true)][string]$Bag,[string]$Namespace='drone1',[double]$Rate=1.0,
    [ValidateSet('gnss_imu','gnss_imu_5g','camera_imu','dgnss_imu','dgnss_imu_5g','dgnss_imu_5g_lidar_camera')][string]$Mode='gnss_imu_5g',
    [switch]$UseRecordedClock, [string]$Config='')
$ErrorActionPreference='Stop'
. "$PSScriptRoot\activate.ps1"
if($Namespace -notmatch '^[A-Za-z_][A-Za-z0-9_]*$' -or $Rate -le 0 -or $Rate -gt 2){throw 'Invalid namespace/rate'}
$prefix='/'+$Namespace
$topics=@("$prefix/imu/data","$prefix/ground_truth/local_odometry")
if ($Mode -eq 'camera_imu') {
    $topics += "$prefix/camera/rgb/image_raw","$prefix/camera/rgb/camera_info"
} else {
    $topics += '/simulation/reference_origin','/simulation/geodetic_reference',
        "$prefix/gnss/home","$prefix/control/flight_status"
    if ($Mode -like 'dgnss_*') { $topics += "$prefix/gnss/differential_fix" }
    else { $topics += "$prefix/gnss/fix" }
    if ($Mode -like '*_5g*') { $topics += "$prefix/five_ga/observations" }
}
if ($Mode -like 'dgnss_imu_5g*') {
    $lidar = 'lidar/points'
    $landing = 'navigation/lidar/points'
    if ($Config) {
        $inputs = & python -c "import sys,yaml; from evtol_localization.options import options; o=options(yaml.safe_load(open(sys.argv[1],encoding='utf-8-sig'))['localization']); print(o['exteroceptive']['lidar_topic']); print(o['landing_height']['topic'])" $Config
        if ($LASTEXITCODE -ne 0) { throw 'Invalid replay sensor configuration' }
        $lidar,$landing = $inputs
    }
    $topics += '/tf_static', "$prefix/$landing"
    if ($Mode -eq 'dgnss_imu_5g_lidar_camera') {
        $topics += "$prefix/$lidar","$prefix/camera/rgb/image_raw","$prefix/camera/rgb/camera_info"
    }
}
$topics = @($topics | Select-Object -Unique)
# Wall-time recordings need their original simulation clock. Use exactly one source.
$clockArgs=@('--clock','100')
if ($UseRecordedClock) {
    $clockArgs=@()
    $topics += '/clock'
}
& ros2 bag play $Bag @clockArgs --rate $Rate --topics @topics
if($LASTEXITCODE -ne 0){throw 'Localization bag replay failed'}
