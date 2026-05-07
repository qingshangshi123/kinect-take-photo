# Azure Kinect点云拍照程序 - 构建脚本
$ErrorActionPreference = "Stop"

# 设置变量
$PROJECT_ROOT = Split-Path -Parent $MyInvocation.MyCommand.Path
$BUILD_DIR = "$PROJECT_ROOT\azure_build"
$OUTPUT_DIR = "$PROJECT_ROOT\output"
$BUILD_TYPE = "Release"

# 打印配置信息
Write-Host "========================================" -ForegroundColor Cyan
Write-Host "Azure Kinect点云拍照 - 构建脚本" -ForegroundColor Cyan
Write-Host "========================================" -ForegroundColor Cyan
Write-Host "项目目录: $PROJECT_ROOT" -ForegroundColor White
Write-Host "构建目录: $BUILD_DIR" -ForegroundColor White
Write-Host "输出目录: $OUTPUT_DIR" -ForegroundColor White
Write-Host "========================================" -ForegroundColor Cyan

# 检查Azure Kinect SDK
$AZURE_SDK = "C:\Program Files\Azure Kinect SDK v1.4.2"
if (-not (Test-Path $AZURE_SDK)) {
    Write-Error "Azure Kinect SDK未找到: $AZURE_SDK"
    Write-Host "请先安装Azure Kinect SDK" -ForegroundColor Yellow
    exit 1
}

Write-Host "[OK] Azure Kinect SDK已安装" -ForegroundColor Green
Write-Host "[INFO] 点云拍照不需要PCL库" -ForegroundColor Cyan

# 清理旧的构建目录
Write-Host "准备构建目录..." -ForegroundColor Yellow
if (Test-Path $BUILD_DIR) {
    Write-Host "清理旧的构建目录..." -ForegroundColor Yellow
    Remove-Item -Recurse -Force $BUILD_DIR
}
New-Item -ItemType Directory -Path $BUILD_DIR | Out-Null
Write-Host "[OK] 构建目录已创建" -ForegroundColor Green

# 配置CMake
Write-Host "========================================" -ForegroundColor Yellow
Write-Host "配置CMake..." -ForegroundColor Yellow
Write-Host "========================================" -ForegroundColor Yellow

Push-Location $BUILD_DIR

cmake $PROJECT_ROOT `
    -G "Visual Studio 17 2022" `
    -A x64 `
    -DCMAKE_TOOLCHAIN_FILE="D:/vcpkg/scripts/buildsystems/vcpkg.cmake" `
    -DVCPKG_TARGET_TRIPLET=x64-windows `
    -DCMAKE_BUILD_TYPE=$BUILD_TYPE

if ($LASTEXITCODE -ne 0) {
    Write-Error "CMake配置失败"
    Pop-Location
    exit 1
}

Write-Host "[OK] CMake配置成功" -ForegroundColor Green

# 编译项目
Write-Host "========================================" -ForegroundColor Yellow
Write-Host "编译项目..." -ForegroundColor Yellow
Write-Host "========================================" -ForegroundColor Yellow
cmake --build . --config $BUILD_TYPE -j 8
if ($LASTEXITCODE -ne 0) {
    Write-Error "编译失败"
    Pop-Location
    exit 1
}

Pop-Location
Write-Host "[OK] 编译成功" -ForegroundColor Green

# 创建输出目录
Write-Host "准备输出目录..." -ForegroundColor Yellow
if (-not (Test-Path $OUTPUT_DIR)) {
    New-Item -ItemType Directory -Path $OUTPUT_DIR | Out-Null
}

# 复制可执行文件到输出目录
$EXE_PATH = "$BUILD_DIR\$BUILD_TYPE\azure_kinect_capture.exe"
if (Test-Path $EXE_PATH) {
    Copy-Item $EXE_PATH -Destination "$OUTPUT_DIR\" -Force
    Write-Host "[OK] 可执行文件已复制到输出目录" -ForegroundColor Green
} else {
    Write-Error "可执行文件未找到: $EXE_PATH"
    exit 1
}

# 复制Azure Kinect DLL文件
$AZURE_BIN = "$AZURE_SDK\sdk\windows-desktop\amd64\release\bin"
if (Test-Path $AZURE_BIN) {
    Write-Host "复制Azure Kinect DLL文件..." -ForegroundColor Yellow
    $DLL_FILES = Get-ChildItem -Path $AZURE_BIN -Filter "*.dll"
    foreach ($dll in $DLL_FILES) {
        Copy-Item $dll.FullName -Destination "$OUTPUT_DIR\" -Force
    }
    Write-Host "[OK] Azure Kinect DLL文件已复制" -ForegroundColor Green
}

# 打印结果
Write-Host "========================================" -ForegroundColor Green
Write-Host "构建成功！" -ForegroundColor Green
Write-Host "========================================" -ForegroundColor Cyan
Write-Host "可执行文件: $OUTPUT_DIR\azure_kinect_capture.exe" -ForegroundColor White
Write-Host "输出目录: $OUTPUT_DIR" -ForegroundColor White
Write-Host "========================================" -ForegroundColor Cyan

Write-Host "" -ForegroundColor White
Write-Host "使用方法:" -ForegroundColor Yellow
Write-Host "  1. 连接Azure Kinect设备" -ForegroundColor White
Write-Host "  2. 运行: $OUTPUT_DIR\azure_kinect_capture.exe" -ForegroundColor White
Write-Host "  3. 按 'b' 保存背景点云" -ForegroundColor White
Write-Host "  4. 按 'c' 保存当前点云（放置物体后）" -ForegroundColor White
Write-Host "  5. 按 'q' 退出" -ForegroundColor White
Write-Host "" -ForegroundColor White
Write-Host "生成的文件:" -ForegroundColor Yellow
Write-Host "  - background.pcd (背景点云)" -ForegroundColor White
Write-Host "  - current.pcd (当前点云)" -ForegroundColor White
Write-Host "" -ForegroundColor White
Write-Host "注意: 生成的PCD文件可以直接用于物体检测" -ForegroundColor Cyan
Write-Host "      或者手动转换为其他格式" -ForegroundColor Cyan