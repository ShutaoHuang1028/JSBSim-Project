项目使用VS2022在X64架构进行编译

依赖库
JSBSim.lib
ws2_32.lib
prep_plot.lib
opengl32.lib
glfw3dll.lib
imgui.lib
implot.lib

主体代码在MyJSBSim_Main项目中包含
JSBSim.cpp
SimpleAircraftSim.cpp
SimpleAircraftSim.h

添依赖后构建项目，选择debug X64后运行后会加载"scripts/737_cruise.xml"关于737的一个脚本文件
