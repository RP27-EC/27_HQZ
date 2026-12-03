param(
    [ValidateSet('Setup','Build','FlashJLink','FlashDAPLink')]
    [string]$Mode = 'Setup', # 初始化/编译/指定探针烧录
    [string]$BuildDirectory = '', # 可选CMake构建目录
    [string]$TargetName = '', # 可选CMake固件目标
    [string]$Profile = 'Debug' # CLion构建配置名称
)
$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$stateDir = Join-Path $root '.miaoboard'
$statePath = Join-Path $stateDir 'config.json'
$utf8 = New-Object System.Text.UTF8Encoding($false)

function Write-Text([string]$Path, [string]$Text) {
    [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($Path)) | Out-Null
    [IO.File]::WriteAllText($Path,$Text,$utf8)
}
function Escape-Xml([string]$Value) {
    return [Security.SecurityElement]::Escape($Value)
}
function Find-Tool([string]$Name, [string[]]$Paths) {
    $command = Get-Command $Name -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($command) { return $command.Source }
    foreach ($path in $Paths) {
        $file = Get-Item -Path $path -ErrorAction SilentlyContinue | Sort-Object FullName -Descending | Select-Object -First 1
        if ($file) { return $file.FullName }
    }
    throw "Tool missing: $Name. Install/configure it manually; no dependency is installed by this script."
}
function Run-Tool([string]$Executable, [string[]]$Arguments) {
    & $Executable @Arguments
    if ($LASTEXITCODE -ne 0) { throw "Command failed ($LASTEXITCODE): $Executable" }
}
function Locate-CMake([string]$ProjectRoot) {
    $minimum = [version]'3.22'
    $entryFile = Join-Path $ProjectRoot 'CMakeLists.txt'
    if (Test-Path -LiteralPath $entryFile) {
        $entryText = [IO.File]::ReadAllText($entryFile)
        $requirement = [regex]::Match($entryText, '(?im)^\s*cmake_minimum_required\s*\(\s*VERSION\s+([0-9]+\.[0-9]+(?:\.[0-9]+)?)')
        if ($requirement.Success) { $minimum = [version]$requirement.Groups[1].Value }
    }
    $candidates = @()
    $candidates += @(Get-Command cmake.exe -All -ErrorAction SilentlyContinue | ForEach-Object Source)
    $clionPaths = @(Get-Command clion64.exe -All -ErrorAction SilentlyContinue | ForEach-Object Source)
    $clionPaths += @(Get-Process clion64 -ErrorAction SilentlyContinue | ForEach-Object Path)
    foreach ($clionPath in ($clionPaths | Select-Object -Unique)) {
        if ($clionPath) {
            $candidates += Join-Path (Split-Path -Parent $clionPath) 'cmake/win/x64/bin/cmake.exe'
        }
    }
    $candidates += @(Get-Item -Path 'C:/Program Files/JetBrains/CLion*/bin/cmake/win/x64/bin/cmake.exe','C:/Program Files/CMake/bin/cmake.exe' -ErrorAction SilentlyContinue | ForEach-Object FullName)
    $usable = @()
    foreach ($candidate in ($candidates | Where-Object { $_ } | Select-Object -Unique)) {
        if (-not (Test-Path -LiteralPath $candidate -PathType Leaf)) { continue }
        try {
            $versionLines = & $candidate --version 2>&1
            if ($LASTEXITCODE -ne 0) { continue }
            $versionMatch = [regex]::Match(($versionLines -join ' '), 'cmake version\s+([0-9]+\.[0-9]+\.[0-9]+)')
            if ($versionMatch.Success) {
                $usable += [pscustomobject]@{
                    Path = $candidate # CMake程序绝对路径
                    Version = [version]$versionMatch.Groups[1].Value # CMake语义版本
                }
            }
        } catch { continue }
    }
    $selected = $usable | Where-Object { $_.Version -ge $minimum } | Sort-Object Version -Descending | Select-Object -First 1
    if (-not $selected) {
        $available = ($usable | ForEach-Object { "$($_.Version): $($_.Path)" }) -join [Environment]::NewLine
        throw "CMake >= $minimum required. No compatible version found. Detected versions:`n$available"
    }
    Write-Host "CMake $($selected.Version): $($selected.Path) (required >= $minimum)"
    return $selected.Path
}

function Read-CMakeCache([string]$Path) {
    $values = @{}
    if (Test-Path -LiteralPath $Path) {
        foreach ($line in [IO.File]::ReadAllLines($Path)) {
            if ($line -match '^([^/#][^:=]*):[^=]+=(.*)$') { $values[$matches[1]] = $matches[2] }
        }
    }
    return $values
}
function Build-Firmware($State) {
    if ($State.Backend -ne 'CMake') { throw 'Old build state found. Close the project and rerun MiaoBoard-Setup.cmd.' }
    if (-not (Test-Path -LiteralPath (Join-Path $State.BuildDir 'CMakeCache.txt'))) {
        throw 'CMake cache missing. Configure the project and rerun setup.'
    }
    $env:PATH = $State.ToolPath + ';' + $env:PATH
    $arguments = @('--build',$State.BuildDir,'--target',$State.Target,'--parallel','4')
    if ($State.BuildType) { $arguments += @('--config',$State.BuildType) }
    Run-Tool $State.CMake $arguments
    if (-not (Test-Path -LiteralPath $State.Artifact)) { throw 'CMake ELF output missing.' }
}
function Read-Xml([string]$Path, [string]$Initial) {
    if (Test-Path -LiteralPath $Path) {
        $document = New-Object System.Xml.XmlDocument
        $document.Load($Path)
        return $document
    }
    return [xml]$Initial
}
function Get-Component([xml]$Document, [string]$Name) {
    $node = $Document.SelectSingleNode("/project/component[@name='$Name']")
    if (-not $node) {
        $node = $Document.CreateElement('component')
        $node.SetAttribute('name',$Name)
        $Document.DocumentElement.AppendChild($node) | Out-Null
    }
    return ,$node
}

try {
    if ($Mode -ne 'Setup') {
        if (-not (Test-Path -LiteralPath $statePath)) { throw 'Run MiaoBoard-Setup.cmd first.' }
        $state = Get-Content -LiteralPath $statePath -Raw -Encoding UTF8 | ConvertFrom-Json
        if ($state.Root -ne $root) { throw 'Project moved; rerun setup before building/flashing.' }
        Build-Firmware $state
        if ($Mode -eq 'Build') { exit 0 }
        $artifact = $state.Artifact
        if ($Mode -eq 'FlashJLink') {
            $commandFile = Join-Path $stateDir 'flash.jlink'
            Write-Text $commandFile ("r`nh`nloadfile `"$($artifact.Replace('\','/'))`"`nr`ng`nexit`n")
            Run-Tool $state.Commander @('-Device','STM32H723VG','-If','SWD','-Speed','1000','-AutoConnect','1','-ExitOnError','1','-NoGui','1','-CommandFile',$commandFile)
        } else {
            $program = 'program "' + $artifact.Replace('\','/') + '" verify reset exit'
            Run-Tool $state.OpenOCD @('-s',$state.OpenOCDScripts,'-f',(Join-Path $root 'STM32H723-CMSIS-DAP.cfg'),'-c','gdb_port disabled','-c','tcl_port disabled','-c','telnet_port disabled','-c',$program)
        }
        exit 0
    }

    if (-not (Test-Path -LiteralPath (Join-Path $root 'CMakeLists.txt'))) {
        throw 'CMakeLists.txt missing. Generate/adapt an STM32H723VG GCC/CMake project first. Keil is never used by this tool.'
    }
    foreach ($ioc in @(Get-ChildItem -LiteralPath $root -Filter '*.ioc' -File)) {
        $deviceLine = [IO.File]::ReadAllLines($ioc.FullName) | Where-Object { $_ -match '^Mcu.Name=' }
        if ($deviceLine -and $deviceLine -notmatch '=STM32H723VG') { throw "This template requires STM32H723VG: $deviceLine" }
    }
    if (-not $BuildDirectory) {
        if (Test-Path -LiteralPath (Join-Path $root 'cmake-build-debug/CMakeCache.txt')) {
            $BuildDirectory = Join-Path $root 'cmake-build-debug'
        } else { $BuildDirectory = Join-Path $root 'build/miaoboard' }
    }
    if (-not [IO.Path]::IsPathRooted($BuildDirectory)) { $BuildDirectory = Join-Path $root $BuildDirectory }
    $buildDir = [IO.Path]::GetFullPath($BuildDirectory)
    if (-not $buildDir.StartsWith($root + '',[StringComparison]::OrdinalIgnoreCase)) { throw 'Use a build directory inside the project root.' }
    $cachePath = Join-Path $buildDir 'CMakeCache.txt'
    $cache = Read-CMakeCache $cachePath
    if ($cache.Count -and [IO.Path]::GetFullPath($cache['CMAKE_HOME_DIRECTORY']) -ne $root) {
        throw 'CMake cache belongs to another source directory. Configure a fresh build directory manually.'
    }
    $cmake = Locate-CMake $root
    $gcc = Find-Tool 'arm-none-eabi-gcc.exe' @('G:/stm32cubeclt/STM32CubeCLT*/GNU-tools-for-STM32/bin/arm-none-eabi-gcc.exe')
    if ($cache['CMAKE_MAKE_PROGRAM']) {
        $builder = $cache['CMAKE_MAKE_PROGRAM']
        if (-not (Test-Path -LiteralPath $builder)) { throw "Cached build tool missing: $builder. Reload the CMake cache in CLion first." }
    } else { $builder = Find-Tool 'ninja.exe' @('G:/stm32cubeclt/STM32CubeCLT*/Ninja/bin/ninja.exe') }
    $toolPath = (Split-Path $gcc) + ';' + (Split-Path $builder)
    $env:PATH = $toolPath + ';' + $env:PATH
    $replyDir = Join-Path $buildDir '.cmake/api/v1/reply'
    $indexFile = Get-ChildItem -LiteralPath $replyDir -Filter 'index-*.json' -ErrorAction SilentlyContinue | Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $indexFile) {
        Write-Text (Join-Path $buildDir '.cmake/api/v1/query/codemodel-v2') ''
        $arguments = @('-S',$root,'-B',$buildDir)
        if (-not $cache.Count) { $arguments += @('-G','Ninja','-DCMAKE_BUILD_TYPE=Debug') }
        Run-Tool $cmake $arguments
        $indexFile = Get-ChildItem -LiteralPath $replyDir -Filter 'index-*.json' | Sort-Object LastWriteTime -Descending | Select-Object -First 1
    }
    if (-not $indexFile) { throw 'CMake File API reply missing.' }
    $cache = Read-CMakeCache $cachePath
    if ([IO.Path]::GetFileNameWithoutExtension($cache['CMAKE_C_COMPILER']) -ne 'arm-none-eabi-gcc') {
        throw 'CMake must use arm-none-eabi-gcc; no host compiler or Keil build is accepted.'
    }
    $index = Get-Content -LiteralPath $indexFile.FullName -Raw -Encoding UTF8 | ConvertFrom-Json
    $modelFile = $index.objects | Where-Object kind -eq 'codemodel' | Select-Object -First 1 -ExpandProperty jsonFile
    if (-not $modelFile) { throw 'CMake codemodel missing. Reload CMake after requesting codemodel-v2.' }
    $model = Get-Content -LiteralPath (Join-Path $replyDir $modelFile) -Raw -Encoding UTF8 | ConvertFrom-Json
    $configuration = $model.configurations | Where-Object { $_.name -eq $cache['CMAKE_BUILD_TYPE'] } | Select-Object -First 1
    if (-not $configuration) { $configuration = $model.configurations | Select-Object -First 1 }
    $firmwares = @()
    foreach ($entry in $configuration.targets) {
        $detail = Get-Content -LiteralPath (Join-Path $replyDir $entry.jsonFile) -Raw -Encoding UTF8 | ConvertFrom-Json
        if ($detail.type -eq 'EXECUTABLE' -and $detail.artifacts.Count -eq 1 -and (-not $TargetName -or $detail.name -eq $TargetName)) {
            $detail | Add-Member -NotePropertyName BoardProjectIndex -NotePropertyValue $entry.projectIndex
            $firmwares += $detail
        }
    }
    if ($firmwares.Count -ne 1) { throw 'Select one CMake executable firmware with -TargetName.' }
    $firmware = $firmwares[0]
    $TargetName = [string]$firmware.name
    $artifact = [IO.Path]::GetFullPath((Join-Path $buildDir $firmware.artifacts[0].path))
    $cmakeProject = $configuration.projects[$firmware.BoardProjectIndex].name
    $commander = Find-Tool 'JLink.exe' @('C:/Program Files/SEGGER/JLink*/JLink.exe')
    $server = Join-Path (Split-Path $commander) 'JLinkGDBServerCL.exe'
    if (-not (Test-Path -LiteralPath $server)) { throw 'J-Link GDB Server missing.' }
    $openocd = Find-Tool 'openocd.exe' @('C:/ClionToolchains/OpenOCD*/bin/openocd.exe')
    $scripts = Join-Path (Split-Path (Split-Path $openocd)) 'share/openocd/scripts'
    if (-not (Test-Path -LiteralPath (Join-Path $scripts 'target/stm32h7x.cfg'))) { throw 'OpenOCD STM32H7 target script missing.' }
    $cfgPath = Join-Path $root 'STM32H723-CMSIS-DAP.cfg'
    if (-not (Test-Path -LiteralPath $cfgPath)) {
        Write-Text $cfgPath "source [find interface/cmsis-dap.cfg]`ncmsis_dap_backend auto`ntransport select swd`nsource [find target/stm32h7x.cfg]`nadapter speed 1000 ;# SWD时钟，单位kHz`n"
    }
    $state = [ordered]@{
        Root = $root # 当前工程绝对路径
        Backend = 'CMake' # 仅允许CMake后端
        CMake = $cmake # CMake程序绝对路径
        BuildDir = $buildDir # 当前构建目录绝对路径
        BuildType = [string]$cache['CMAKE_BUILD_TYPE'] # 空值表示单配置默认值
        Profile = $Profile # CLion的构建配置名称
        Target = $TargetName # File API固件目标名
        Artifact = $artifact # 当前ELF绝对路径
        ToolPath = $toolPath # GCC及构建工具搜索目录
        Commander = $commander # SEGGER下载程序路径
        OpenOCD = $openocd # OpenOCD程序绝对路径
        OpenOCDScripts = $scripts # H7脚本搜索目录
    }
    $idea = Join-Path $root '.idea'
    $projectName = Split-Path $root -Leaf # CLion工程显示名
    $ideaNamePath = Join-Path $idea '.name'
    if (Test-Path -LiteralPath $ideaNamePath) {
        $ideaName = [IO.File]::ReadAllText($ideaNamePath).Trim()
        if ($ideaName) { $projectName = $ideaName }
    }
    $scriptPath = Escape-Xml $PSCommandPath
    $powershell = Escape-Xml (Join-Path $PSHOME 'powershell.exe')
    $buildArgs = '-NoProfile -ExecutionPolicy Bypass -File &quot;' + $scriptPath + '&quot; -Mode Build'
    $toolPath = Join-Path $idea 'tools/MiaoBoard.xml'
    if ((Test-Path -LiteralPath $toolPath) -and -not (Test-Path -LiteralPath $statePath)) { throw 'MiaoBoard tools already exist; no overwrite.' }
    Write-Text $toolPath "<toolSet name=`"MiaoBoard`"><tool name=`"Build`" useConsole=`"true`" disabled=`"false`" showInMainMenu=`"true`" showInEditor=`"false`" showInProject=`"false`" showInSearchPopup=`"false`" showConsoleOnStdOut=`"true`" showConsoleOnStdErr=`"true`" synchronizeAfterRun=`"true`"><exec><option name=`"COMMAND`" value=`"$powershell`"/><option name=`"PARAMETERS`" value=`"$buildArgs`"/><option name=`"WORKING_DIRECTORY`" value=`"`$ProjectFileDir`$`"/></exec></tool></toolSet>"
    $targetsPath = Join-Path $idea 'customTargets.xml'
    $targets = Read-Xml $targetsPath '<project version="4"/>'
    $component = Get-Component $targets 'CLionExternalBuildManager'
    $ownedTargetId = '160a6a2b-246d-4ccb-b8c9-c931bd1d547e' # 妙板外部构建标识
    $existing = $component.SelectSingleNode("target[@name='MiaoBoard']")
    if ($existing -and $existing.id -ne $ownedTargetId) { throw 'Unrelated MiaoBoard build target exists.' }
    if ($existing) { $component.RemoveChild($existing) | Out-Null }
    $fragment = $targets.CreateDocumentFragment()
    $fragment.InnerXml = '<target id="160a6a2b-246d-4ccb-b8c9-c931bd1d547e" name="MiaoBoard" defaultType="TOOL"><configuration id="ebd54498-844b-49d0-a0cb-962625959347" name="MiaoBoard"><build type="TOOL"><tool actionId="Tool_MiaoBoard_Build"/></build></configuration></target>'
    $component.AppendChild($fragment) | Out-Null
    Write-Text $targetsPath $targets.OuterXml
    $jlinkId = '4f335f9c-1956-423d-8f45-cc8916af48cd' # J-Link调试配置标识
    $dapId = 'bc7bfc12-29fb-4ab9-936b-8b23decd9181' # DAPLink调试配置标识
    $localId = 'c38b2830-0a4b-411d-8178-9b8e6e6b1b67' # 烧录入口本地配置标识
    $serverArgs = '-s "' + $scripts + '" -f "' + $cfgPath + '" -c "gdb_port 3333" -c "tcl_port disabled" -c "telnet_port disabled"'
    $profilesPath = Join-Path $idea 'debug-profiles.xml'
    $profiles = Read-Xml $profilesPath '<project version="4"/>'
    $component = Get-Component $profiles 'Debug Profiles'
    $list = $component.SelectSingleNode('debug-profiles')
    if (-not $list) { $list = $profiles.CreateElement('debug-profiles'); $component.AppendChild($list) | Out-Null }
    foreach ($id in @($jlinkId,$dapId,$localId)) {
        $old = $list.SelectSingleNode("debug-profile[option[@name='id' and @value='$id']]")
        if ($old) { $list.RemoveChild($old) | Out-Null }
    }
    $fragment = $profiles.CreateDocumentFragment()
    # 默认SWD/始终下载，速度1000kHz
    $fragment.InnerXml = @"
<debug-profile><option name="id" value="$jlinkId"/><option name="type" value="jlink"/><option name="name" value="MiaoBoard J-Link"/><settings><server><option name="executable" value="$(Escape-Xml $server)"/><option name="device" value="STM32H723VG"/><option name="frequency" value="1000"/></server><device><option name="warmUpMs" value="1000"/><option name="resetCommand" value="monitor reset"/><option name="isResetAfterLoad" value="true"/></device><gdb><option name="gdbServerPort" value="2331"/></gdb></settings></debug-profile>
<debug-profile><option name="id" value="$dapId"/><option name="type" value="generic-gdbserver"/><option name="name" value="MiaoBoard DAPLink"/><settings><server><option name="isEnabled" value="true"/><option name="executable" value="$(Escape-Xml $openocd)"/><option name="arguments" value="$(Escape-Xml $serverArgs)"/></server><device><option name="warmUpMs" value="1000"/><option name="resetCommand" value="monitor reset halt"/><option name="isResetAfterLoad" value="true"/></device><gdb><option name="gdbRemoteString" value="127.0.0.1:3333"/><option name="persistentSession" value="false"/></gdb></settings></debug-profile>
<debug-profile><option name="id" value="$localId"/><option name="type" value="gdb"/><option name="name" value="MiaoBoard Flash Local"/><settings/></debug-profile>
"@
    $list.AppendChild($fragment) | Out-Null
    Write-Text $profilesPath $profiles.OuterXml
    $workspacePath = Join-Path $idea 'workspace.xml'
    $workspace = Read-Xml $workspacePath '<project version="4"/>'
    $selection = Get-Component $workspace 'SelectedDebugProfileService'
    if ($selection.InnerText.Trim()) { $selected = $selection.InnerText | ConvertFrom-Json }
    else { $selected = [pscustomobject]@{profileIdByStamp=@(); modificationCount=0} }
    $entries = @($selected.profileIdByStamp | Where-Object { $_.first.'##RUN_CONFIGURATION##' -notmatch '\.MiaoBoard-(JLink|DAPLink)-(Flash|Debug)$' })
    foreach ($probe in @('JLink','DAPLink')) {
        foreach ($action in @('Flash','Debug')) {
            $name = "MiaoBoard-$probe-$action"
            $runPath = Join-Path $idea "runConfigurations/$name.xml"
            if ((Test-Path -LiteralPath $runPath) -and -not (Test-Path -LiteralPath $statePath)) { throw "Existing run configuration: $name" }
            $profileId = if ($action -eq 'Flash') { $localId } elseif ($probe -eq 'JLink') { $jlinkId } else { $dapId }
            if ($action -eq 'Flash') {
                $arguments = '-NoProfile -ExecutionPolicy Bypass -File &quot;' + $scriptPath + '&quot; -Mode Flash' + $probe
                $xml = "<configuration default=`"false`" name=`"$name`" type=`"CLionExternalRunConfiguration`" factoryName=`"Application`" PROJECT_NAME=`"$(Escape-Xml $projectName)`" TARGET_NAME=`"MiaoBoard`" CONFIG_NAME=`"MiaoBoard`" RUN_PATH=`"$powershell`" PROGRAM_PARAMS=`"$arguments`" WORKING_DIR=`"file://`$PROJECT_DIR`$`" PASS_PARENT_ENVS_2=`"true`"><method v=`"2`"/></configuration>"
                $prefixes = @('自定义构建应用程序','Custom Build Application')
            } else {
                $port = if ($probe -eq 'JLink') { '2331' } else { '3333' }
                $debugServer = if ($probe -eq 'JLink') { $server } else { $openocd }
                $arguments = if ($probe -eq 'JLink') { '-device STM32H723VG -if SWD -speed 1000 -endian little -port 2331 -singlerun' } else { $serverArgs }
                $reset = if ($probe -eq 'JLink') { 'monitor reset' } else { 'monitor reset halt' }
                $xml = "<configuration default=`"false`" name=`"$name`" type=`"com.jetbrains.cidr.embedded.customgdbserver.type`" factoryName=`"com.jetbrains.cidr.embedded.customgdbserver.factory`" PROJECT_NAME=`"$(Escape-Xml $cmakeProject)`" TARGET_NAME=`"$(Escape-Xml $TargetName)`" CONFIG_NAME=`"$(Escape-Xml $Profile)`" RUN_TARGET_NAME=`"$(Escape-Xml $TargetName)`" RUN_TARGET_PROJECT_NAME=`"$(Escape-Xml $cmakeProject)`" RUN_PATH=`"$(Escape-Xml $artifact)`" PROGRAM_PARAMS=`"$(Escape-Xml $arguments)`" version=`"1`"><custom-gdb-server version=`"1`" executable=`"$(Escape-Xml $debugServer)`" gdb-connect=`"127.0.0.1:$port`" warmup-ms=`"1000`" download-type=`"ALWAYS`" reset-cmd=`"$reset`" reset-type=`"AFTER_DOWNLOAD`"><debugger kind=`"GDB`" isBundled=`"true`"/></custom-gdb-server><method v=`"2`"><option name=`"ToolBeforeRunTask`" enabled=`"true`" actionId=`"Tool_MiaoBoard_Build`"/></method></configuration>"
                $prefixes = @('嵌入式 GDB 服务器','Embedded GDB Server')
            }
            Write-Text $runPath "<component name=`"ProjectRunConfigurationManager`">$xml</component>"
            foreach ($prefix in $prefixes) {
                foreach ($withTarget in @($false,$true)) {
                    $stamp = [ordered]@{'##RUN_CONFIGURATION##'="$prefix.$name"}
                    if ($withTarget) { $stamp['cmake']='CMakeBuildProfile:' + $Profile }
                    $entries += [pscustomobject]@{first=$stamp; second=$profileId}
                }
            }
        }
    }
    $selected.profileIdByStamp = $entries
    $selected.modificationCount = [int]$selected.modificationCount + 1
    $selection.InnerText = $selected | ConvertTo-Json -Depth 8
    Write-Text $workspacePath $workspace.OuterXml
    Write-Text $statePath ($state | ConvertTo-Json)
    Write-Host "Configured: CMake + ARM GCC / $TargetName / STM32H723VG / J-Link + DAPLink. Reopen the project in CLion."
    Write-Host 'Setup only: no firmware build, dependency installation, flashing or probe connection. A missing CMake cache may require compiler detection.'
} catch {
    Write-Host $_.Exception.Message -ForegroundColor Red
    exit 1
}
