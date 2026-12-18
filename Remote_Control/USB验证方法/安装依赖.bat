@echo off
chcp 65001 >nul
echo 正在安装 hidapi（USB HID 验证依赖）...
python -m pip install hidapi
echo.
echo 安装完成，可以关闭本窗口。
pause
