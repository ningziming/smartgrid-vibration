$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$source = Join-Path $root '源代码'
$output = $root
$compiler = 'C:\Windows\Microsoft.NET\Framework\v4.0.30319\csc.exe'

$sources = @(
    (Join-Path $source 'MotionModel.cs'),
    (Join-Path $source 'ResponsiveAnimation.cs'),
    (Join-Path $source 'MlPredictor.cs'),
    (Join-Path $source 'MlModel.cs'),
    (Join-Path $source 'ExperimentRecords.cs'),
    (Join-Path $source 'TelemetryProtocol.cs'),
    (Join-Path $source 'DataEngine.cs'),
    (Join-Path $source 'AnimationControls.cs'),
    (Join-Path $source 'MainForm.cs'),
    (Join-Path $source 'SelfTests.cs'),
    (Join-Path $source 'ResponseTests.cs'),
    (Join-Path $source 'Program.cs')
)

$model = (Resolve-Path (Join-Path $root '..\..\..\ml\models\smartgrid_ml_model.json')).Path
$references = @(
    "/resource:$model,smartgrid_ml_model.json",
    '/reference:System.dll',
    '/reference:System.Core.dll',
    '/reference:System.Xml.dll',
    '/reference:System.Runtime.Serialization.dll',
    '/reference:System.Drawing.dll',
    '/reference:System.Windows.Forms.dll'
)
$applicationOutput = Join-Path $output 'SmartGridAnimationEngine.exe'
$selfTestOutput = Join-Path $output 'SmartGridAnimationSelfTest.exe'

& $compiler /nologo /optimize+ /platform:anycpu /target:winexe `
    "/out:$applicationOutput" $references $sources
if ($LASTEXITCODE -ne 0) { throw 'Animation application build failed.' }

& $compiler /nologo /optimize+ /platform:anycpu /target:exe `
    "/out:$selfTestOutput" $references $sources
if ($LASTEXITCODE -ne 0) { throw 'Self-test build failed.' }

Write-Output "BUILD_OK=$output"
