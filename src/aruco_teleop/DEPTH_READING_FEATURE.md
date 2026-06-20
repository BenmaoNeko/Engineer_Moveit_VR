# 深度图读取功能说明

## 功能概述

在main.cpp中新增了深度图读取框中央绿点的功能，用于实时读取和显示图像中心区域的深度信息。

## 功能特点

### 1. 中心点深度读取
- 在图像中心绘制一个绿色圆点
- 实时读取该点的深度值
- 将深度值从毫米转换为米显示

### 2. 读取框功能
- 在图像中心绘制一个50x50像素的绿色矩形框
- 计算框内所有有效像素的平均深度值
- 过滤无效深度值（深度为0的像素）

### 3. 信息显示
- 在图像上显示中心点深度和平均深度
- 在控制台输出深度信息
- 实时更新深度数据

## 代码实现

### 主要功能代码位置
```cpp
// 深度图读取框中央绿点功能
Point centerPoint(color_image.cols / 2, color_image.rows / 2);  // 图像中心点
int boxSize = 50;  // 读取框大小

// 绘制读取框
Rect centerBox(centerPoint.x - boxSize/2, centerPoint.y - boxSize/2, boxSize, boxSize);
rectangle(annotatedImg, centerBox, Scalar(0, 255, 0), 2);  // 绿色框

// 在中心绘制绿点
circle(annotatedImg, centerPoint, 3, Scalar(0, 255, 0), -1);
```

### 深度计算
```cpp
// 读取中心点的深度值
uint16_t centerDepth = depth_image.at<uint16_t>(centerPoint.y, centerPoint.x);
float centerDepthMeters = centerDepth * 0.001f;  // 转换为米

// 计算读取框内的平均深度
double totalDepth = 0.0;
int validPixels = 0;

for (int y = centerBox.y; y < centerBox.y + centerBox.height; y++) {
    for (int x = centerBox.x; x < centerBox.x + centerBox.width; x++) {
        if (x >= 0 && x < depth_image.cols && y >= 0 && y < depth_image.rows) {
            uint16_t depth = depth_image.at<uint16_t>(y, x);
            if (depth > 0) {  // 有效深度值
                totalDepth += depth;
                validPixels++;
            }
        }
    }
}
```

## 使用方法

### 1. 运行程序
```bash
cd build
./realsense_demo
```

### 2. 观察效果
- 在"Mine Bin Detection"窗口中可以看到：
  - 图像中心的绿色圆点
  - 50x50像素的绿色矩形框
  - 深度信息文字显示

### 3. 控制台输出
程序会在控制台实时输出：
```
中心点深度: 0.523m, 框内平均深度: 0.521m
```

## 参数调整

### 读取框大小
可以通过修改 `boxSize` 变量来调整读取框的大小：
```cpp
int boxSize = 50;  // 当前设置为50x50像素
```

### 显示位置
可以通过修改 `putText` 函数的坐标参数来调整文字显示位置：
```cpp
putText(annotatedImg, depthText.str(), Point(20, 30), ...);  // 中心深度显示位置
putText(annotatedImg, avgDepthText.str(), Point(20, 60), ...);  // 平均深度显示位置
```

## 注意事项

1. **深度值有效性**：程序会自动过滤深度值为0的无效像素
2. **边界检查**：确保读取框不会超出图像边界
3. **单位转换**：深度值从毫米转换为米显示
4. **实时更新**：每帧都会更新深度信息

## 重投影功能状态

原有的3D重投影功能已被注释掉，不会影响深度读取功能的运行。

