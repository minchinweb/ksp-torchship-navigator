# Draws the KSPedia pages into GameData/TorchshipNavigator/PluginData/KSPedia. Run in PowerShell 7 on Windows.
Add-Type -AssemblyName System.Drawing
$out = Join-Path $PSScriptRoot '../../GameData/TorchshipNavigator/PluginData/KSPedia'
New-Item -ItemType Directory -Force $out | Out-Null
$Z = 1.5; $orange = 255,150,40; $blue = 90,190,255; $green = 110,200,120; $white = 236,240,245; $grey = 165,175,188; $dim = 90,100,114

function Color($c, $a = 255) { [Drawing.Color]::FromArgb($a, $c[0], $c[1], $c[2]) }
function Fill($c, $a = 255) { New-Object Drawing.SolidBrush (Color $c $a) }
function Stroke($c, $w) { $p = New-Object Drawing.Pen (Color $c), ([single]$w); $p.StartCap = 'Round'; $p.EndCap = 'Round'; $p }
function Start-Page($title) {
    $script:page = New-Object Drawing.Bitmap ([int](1024 * $Z)), ([int](768 * $Z))
    $script:g = [Drawing.Graphics]::FromImage($page)
    $g.SmoothingMode = 'AntiAlias'; $g.TextRenderingHint = 'AntiAliasGridFit'; $g.InterpolationMode = 'HighQualityBicubic'
    $g.Clear((Color (30,35,43))); $g.ScaleTransform($Z, $Z)
    $g.FillRectangle((Fill (42,49,60)), 0, 0, 1024, 84)
    $g.FillRectangle((Fill $orange), 0, 84, 1024, 4)
    Say $title 40 16 940 34 $white -Bold
}
function Save-Page($name) { $g.Dispose(); $page.Save((Join-Path $out "$name.png"), [Drawing.Imaging.ImageFormat]::Png); $page.Dispose() }
function Say($text, $x, $y, $w, $size, $c = $white, [switch]$Bold, [switch]$Middle) {
    $font = New-Object Drawing.Font 'Segoe UI', ([single]$size), $(if ($Bold) { 'Bold' } else { 'Regular' }), 'Pixel'
    $format = New-Object Drawing.StringFormat; if ($Middle) { $format.Alignment = 'Center' }
    $box = New-Object Drawing.RectangleF ([single]$x), ([single]$y), ([single]$w), 700
    $g.DrawString($text, $font, (Fill $c), $box, $format)
    $g.MeasureString($text, $font, (New-Object Drawing.SizeF ([single]$w), 700), $format).Height | Out-Null
}
function Disc($x, $y, $r, $c) { $g.FillEllipse((Fill $c), [single]($x - $r), [single]($y - $r), [single](2 * $r), [single](2 * $r)) }
function Step($n, $y, $head, $text, $x = 40, $w = 520) {
    Disc ($x + 18) ($y + 19) 18 $orange; Say "$n" $x ($y + 4) 37 22 (30,35,43) -Bold -Middle
    Say $head ($x + 50) $y $w 21 $white -Bold; Say $text ($x + 50) ($y + 27) $w 18 $grey
}
# A ship with its nose at an angle (degrees, 0 = right), and its flame.
function Ship($x, $y, $angle, $flame) {
    $s = $g.Save(); $g.TranslateTransform([single]$x, [single]$y); $g.RotateTransform([single]$angle)
    if ($flame) { $g.FillPolygon((Fill $flame), [Drawing.PointF[]]@((New-Object Drawing.PointF -26,-9), (New-Object Drawing.PointF -66,0), (New-Object Drawing.PointF -26,9))) }
    $g.FillPolygon((Fill $white), [Drawing.PointF[]]@((New-Object Drawing.PointF 34,0), (New-Object Drawing.PointF 14,-12), (New-Object Drawing.PointF -24,-12), (New-Object Drawing.PointF -24,12), (New-Object Drawing.PointF 14,12)))
    $g.FillEllipse((Fill (45,75,110)), 4, -5, 10, 10); $g.Restore($s)
}

# 1: what it is
Start-Page 'Torchship Navigator'
Say 'A torch ship has an engine so good that it never has to coast. It speeds up for half of the way, turns around, and brakes for the other half. That is a brachistochrone trip: the quickest way there.' 40 108 944 23
$y = 330
$g.DrawLine((Stroke $orange 5), 120, $y, 512, $y); $g.DrawLine((Stroke $blue 5), 512, $y, 904, $y)
Disc 90 $y 46 $blue; Disc 934 $y 46 $green
Ship 300 ($y - 50) 0 $orange; Ship 512 ($y - 58) -90 $null; Ship 730 ($y - 50) 180 $blue
$g.DrawArc((Stroke $white 4), 462, ($y - 108), 100, 100, 200, 140)
Say '1. Speed up' 190 ($y + 22) 220 23 $orange -Bold -Middle; Say '2. Flip' 402 ($y + 22) 220 23 $white -Bold -Middle; Say '3. Brake' 620 ($y + 22) 220 23 $blue -Bold -Middle
Say 'Torchship Navigator plans that trip for you, and keeps correcting it on the way.' 40 432 944 23 $white -Bold
$lines = @(
    'To planets, to moons, and to ships in orbit. No transfer windows.',
    'Down to a place on the ground, if you activate navigation to a waypoint.',
    'With ordinary rockets too: let the engines rest on the way, and it plans burn, coast, burn.',
    'In the VAB and SPH, the same button shows what a trip needs and what your ship has.')
$y = 482; foreach ($l in $lines) { Disc 54 ($y + 14) 5 $orange; Say $l 76 $y 900 20; $y += 38 }
$icon = [Drawing.Image]::FromFile((Join-Path $PSScriptRoot '../../GameData/TorchshipNavigator/Icons/toolbar.png'))
$g.FillRectangle((Fill (62,71,85)), 40, 668, 58, 58); $g.DrawImage($icon, 50, 678, 38, 38); $icon.Dispose()
Say 'Look for this button in the toolbar, in flight and in the VAB.' 116 682 860 21
Save-Page 'Intro'

# 2: first trip
Start-Page 'Your first trip'
Step 1 112 'Get into orbit' 'With plenty of Δv, and SAS level 3: a pilot with three stars, or a probe core such as the RC-L01. Large reaction wheels help.'
Step 2 204 'Pick where to go' 'Step through the bodies with < and >, and click the name. Or set a ship as your target.'
Step 3 296 'Let the engines rest?' 'Under Show options. With a torch drive, choose Never. With an ordinary rocket, choose Always.'
Step 4 388 'Press Plan' 'Check the arrival time, and that there is fuel for it.'
Step 5 456 'Turn SAS on, and set it to Target' 'KSP''s target is now the direction of the burn. The ship turns to it, and later flips by itself.'
Step 6 548 'Open the throttle fully' 'From here the mod sets the thrust, and cuts the engines on arrival.'
Step 7 640 'Use time warp' 'Or press the button beside the navball. It stops before the start, the flip and the arrival. To burn in high warp you need the Background Thrust mod.'
$shot = [Drawing.Image]::FromFile((Join-Path $PSScriptRoot 'window.png'))
$h = [int](268 * $shot.Height / $shot.Width)
$g.DrawRectangle((Stroke $dim 2), 685, 112, 270, ($h + 2)); $g.DrawImage($shot, 686, 113, 268, $h); $shot.Dispose()
Say 'The planner in flight' 648 ($h + 118) 342 17 $grey -Middle
$shot = [Drawing.Image]::FromFile((Join-Path $PSScriptRoot 'panel.png'))
$h = [int](340 * $shot.Height / $shot.Width)
$g.DrawRectangle((Stroke $dim 2), 648, 550, 342, ($h + 2)); $g.DrawImage($shot, 649, 551, 340, $h); $shot.Dispose()
Say 'Beside the navball' 648 ($h + 556) 342 17 $grey -Middle
Save-Page 'FirstTrip'

# 3: landing and meeting
Start-Page 'Landing and meeting ships'
Say 'Landing' 40 108 440 27 $orange -Bold
Step 1 152 'Activate navigation to a waypoint' 'From a contract, or one that you set with the Waypoint Manager mod.' 40 400
Step 2 246 'Tick Land at, then press Plan' 'The ship arrives above the site already falling, and brakes late.' 40 400
Step 3 340 'Keep SAS on Target' 'It steers to the site and touches down softly.' 40 400
Say 'It does not check how steep the ground is, so pick a flat place. A heavy ship needs strong reaction wheels to steer.' 40 420 440 19 $white
$g.FillPie((Fill (70,80,95)), -80, 640, 640, 400, 180, 180)
$g.DrawBezier((Stroke $orange 4), 60, 530, 190, 505, 262, 520, 266, 632); Ship 266 578 -90 $null
$g.FillPolygon((Fill $green), [Drawing.PointF[]]@((New-Object Drawing.PointF 266,652), (New-Object Drawing.PointF 254,630), (New-Object Drawing.PointF 278,630)))
$g.DrawLine((Stroke $dim 2), 512, 112, 512, 736)
Say 'Meeting a ship' 548 108 440 27 $blue -Bold
Step 1 152 'Set the ship as your target' 'In the map, or by double-clicking on it.' 548 390
Step 2 224 'Press Plan, and fly as usual' 'Your own target comes back on arrival.' 548 390
Say 'The plan meets the other ship exactly: at no distance, and with no speed. Take over in time, and stop a little short.' 548 304 436 19 $white
Say 'Air weakens engines' 548 420 440 27 $orange -Bold
Say 'Many engines for space give little thrust in air. Some torch drives keep only 1% at Kerbin''s sea level. The planner checks the thrust on the ground there, and refuses a landing that the engines cannot make.' 548 462 436 19 $white
Say 'Bring a lander for such places.' 548 608 436 19 $white -Bold
Save-Page 'Landing'

# 4: good to know
Start-Page 'Good to know'
$tips = @(
    @('You are the pilot', 'You set SAS to Target, open the throttle, and drop the stages. There is no autopilot button yet.'),
    @('After loading a save', 'The plan comes back, but set SAS to Target again.'),
    @('Watch the heat', 'A strong engine in time warp can overheat the part next to it. Add radiators.'),
    @('Moons of other planets', 'From the ground, plan to their planet first. Plan to the moon from there.'),
    @('Orbits', 'You arrive in a circular orbit, in the plane in which your target itself goes around.'),
    @('Power', 'A probe with a flat battery cannot start its engines. Bring solar panels for a long coast.'),
    @('Weak engines', 'They spiral out of a low orbit and into the next one. Such a plan takes up to half a minute.'),
    @('Other stars', 'With a planet pack that has them. A bug in KSP can freeze the game on arrival at a star about a light-year away.'))
$y = 112; foreach ($t in $tips) { $g.FillRectangle((Fill $(if (($y / 78) % 2 -lt 1) { $orange } else { $blue })), 40, $y, 5, 62); Say $t[0] 62 ($y - 2) 920 22 $white -Bold; Say $t[1] 62 ($y + 29) 920 19 $grey; $y += 78 }
Save-Page 'Tips'
